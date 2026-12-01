/* ---------------------------------------------------------------------------
 * ethercat_app.c -- EtherCAT CiA 402 servo-drive application (see header).
 * ------------------------------------------------------------------------- */
#include "ethercat_app.h"
#include "ecat_slv.h"
#include "utypes.h"
#include "cia402.h"
#include "sync_unit_regs.h"
#include "foc_drive_regs.h"

_Objects Obj;

static ethercat_app_cfg_t s_cfg;
static cia402_t           s_402;

#define FOC(off) REG32(s_cfg.foc_base, (off))

static const uint32_t FOC_RUN = FOC_CTRL_EN | FOC_CTRL_SRC;

/* SOES callbacks: process data is moved explicitly in ethercat_app_cycle */
void cb_get_inputs(void)  { }
void cb_set_outputs(void) { }

static int valid_mode(int8_t m)
{
    return m == (int8_t)FOC_MODE_CSP || m == (int8_t)FOC_MODE_CSV || m == (int8_t)FOC_MODE_CST;
}

static uint16_t error_code(uint32_t foc_st, uint32_t sync_st)
{
    if (foc_st & FOC_ST_OC)                                return ECAT_ERR_OVERCURRENT;
    if (foc_st & FOC_ST_FOLLOW)                            return ECAT_ERR_FOLLOWING;
    if (sync_st & (SYNC_ST_SP_FAULT | SYNC_ST_SYNC_LOST))  return ECAT_ERR_SYNC;
    if (foc_st & FOC_ST_EXT)                               return ECAT_ERR_SYNC;
    if (foc_st & FOC_ST_ADC_TO)                            return ECAT_ERR_MEASUREMENT;
    return ECAT_ERR_NONE;
}

/* ------------------------------------------------------------------------ */
void ethercat_app_init(const ethercat_app_cfg_t *cfg)
{
    static esc_cfg_t esc;

    s_cfg = *cfg;
    cia402_init(&s_402);

    /* drive: carrier + current sampling running, bridge off (mode 0 from
     * the sync unit until OPERATION_ENABLED) */
    FOC(FOC_REG_CTRL)         = 0u;
    FOC(FOC_REG_PERIOD)       = cfg->period;
    FOC(FOC_REG_DEADTIME)     = cfg->deadtime;
    FOC(FOC_REG_DT_COMP)      = cfg->dt_comp;
    FOC(FOC_REG_KP_I)         = cfg->kp_i;
    FOC(FOC_REG_KI_I)         = cfg->ki_i;
    FOC(FOC_REG_KP_V)         = cfg->kp_v;
    FOC(FOC_REG_KI_V)         = cfg->ki_v;
    FOC(FOC_REG_KP_P)         = cfg->kp_p;
    FOC(FOC_REG_POS_FF)       = 0u;                  /* master sends 0x60B1 / 0x60B2 */
    FOC(FOC_REG_BEMF_K)       = cfg->bemf_k;
    FOC(FOC_REG_VEL_SPW)      = cfg->vel_spw ? cfg->vel_spw : 4096u;
    FOC(FOC_REG_IQ_LIMIT)     = cfg->iq_limit;
    FOC(FOC_REG_VEL_LIMIT)    = cfg->vel_limit;
    FOC(FOC_REG_V_LIMIT)      = cfg->v_limit;
    FOC(FOC_REG_OC_LIMIT)     = cfg->oc_limit;
    FOC(FOC_REG_ELEC_SCALE)   = cfg->elec_scale;
    FOC(FOC_REG_ENC_OFFSET)   = cfg->enc_offset;
    FOC(FOC_REG_I_OFFSET_A)   = cfg->i_offset_a;
    FOC(FOC_REG_I_OFFSET_B)   = cfg->i_offset_b;
    FOC(FOC_REG_FOLLOW_LIMIT) = 1000u;               /* replaced by 0x6065 each cycle */
    FOC(FOC_REG_CTRL)         = FOC_RUN;

    esc.watchdog_cnt = (int)cfg->watchdog_cycles;
    ecat_slv_init(&esc);
}

void ethercat_app_background(void)
{
    ecat_slv_poll();
}

/* ------------------------------------------------------------------------ */
void ethercat_app_cycle(const motion_feedback_t *fb, motion_setpoint_t *sp, void *ctx)
{
    const int32_t  pos     = (int32_t)fb->fb[0];
    const int32_t  vel     = (int32_t)fb->fb[1];
    const int32_t  iq      = (int32_t)fb->fb[2];
    const uint32_t foc_st  = fb->fb[3];
    const uint32_t sync_st = fb->sync_status;
    const int      fault   = (foc_st & (FOC_ST_OC | FOC_ST_FOLLOW | FOC_ST_EXT | FOC_ST_ADC_TO)) != 0u ||
                             (sync_st & (SYNC_ST_SP_FAULT | SYNC_ST_SYNC_LOST)) != 0u;
    const int      still   = vel >= -2 && vel <= 2;
    int8_t         mode;
    int            reached;
    uint16_t       sw;
    (void)ctx;

    /* 1. RxPDO */
    DIG_process(DIG_PROCESS_OUTPUTS_FLAG | DIG_PROCESS_WD_FLAG);
    mode    = Obj.ModesOfOperation;
    reached = still && (mode != (int8_t)FOC_MODE_CSP ||
                        (Obj.TargetPosition - pos <= 10 && pos - Obj.TargetPosition <= 10));

    /* 2. CiA 402 */
    sw = cia402_step(&s_402, Obj.Controlword, fault, still, reached);
    if (s_402.fault_reset_req) {
        if (sync_st & (SYNC_ST_SP_FAULT | SYNC_ST_SYNC_LOST))
            motion_node_request_sync_fault_clear();
        FOC(FOC_REG_CTRL) = FOC_RUN | FOC_CTRL_FAULT_CLR;
    }
    FOC(FOC_REG_FOLLOW_LIMIT) = Obj.FollowingErrorWindow;

    /* 3. setpoints for the next SYNC0 edge */
    sp->sp[0] = (uint32_t)pos;                       /* default: hold where we are */
    sp->sp[1] = 0u;
    sp->sp[2] = 0u;
    sp->sp[3] = FOC_MODE_OFF;
    if (s_402.state == CIA402_OPERATION_ENABLED && valid_mode(mode)) {
        sp->sp[3] = (uint32_t)(uint8_t)mode;
        if (mode == (int8_t)FOC_MODE_CSP) {
            sp->sp[0] = (uint32_t)Obj.TargetPosition;
            sp->sp[1] = (uint32_t)Obj.VelocityOffset;
            sp->sp[2] = (uint32_t)(int32_t)Obj.TorqueOffset;
        } else if (mode == (int8_t)FOC_MODE_CSV) {
            sp->sp[1] = (uint32_t)(Obj.TargetVelocity + Obj.VelocityOffset);
            sp->sp[2] = (uint32_t)(int32_t)Obj.TorqueOffset;
        } else {
            sp->sp[2] = (uint32_t)((int32_t)Obj.TargetTorque + Obj.TorqueOffset);
        }
    } else if (s_402.state == CIA402_QUICK_STOP_ACTIVE) {
        sp->sp[3] = FOC_MODE_CSV;                     /* brake to standstill */
    }

    /* 4. TxPDO */
    Obj.Statusword              = sw;
    Obj.PositionActual          = pos;
    Obj.VelocityActual          = vel;
    Obj.TorqueActual            = (int16_t)iq;
    Obj.ModesOfOperationDisplay = (int8_t)sp->sp[3];
    Obj.ErrorCode               = error_code(foc_st, sync_st);
    if (Obj.ErrorCode == ECAT_ERR_NONE && s_402.state == CIA402_OPERATION_ENABLED && !valid_mode(mode))
        Obj.ErrorCode = ECAT_ERR_MODE;
    DIG_process(DIG_PROCESS_INPUTS_FLAG);
}
