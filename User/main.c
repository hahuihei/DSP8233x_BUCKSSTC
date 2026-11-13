#include "DSP2833x_Device.h"
#include "DSP2833x_Examples.h"
#include "adc.h"
#include "pwm.h"
#include "mpcc.h"
#include "../APP/pid/pid.h"
#include <string.h>

#define CTL_MPC   1

/* PI 周期对齐 MPC: 置 1 时 PI 每拍结束后忙等补齐到 TARGET_CYCLE_US, 使控制周期与 MPC 一致;
   置 0 时立即关闭延迟(恢复快速 PI) */
#define PI_MATCH_MPC       0
#define TARGET_CYCLE_US    1370   /* 目标周期(µs), 取 MPC 模式下 monitor_control_cycle 的值 */

/* 负载检测去抖: 连续 RL_VOTE_N 拍一致才切换, 切换后锁存 RL_LOCK_M 拍不再检测.
   RL_VOTE_N 必须大于滤波穿越一个中间量化区间的拍数(约 1.1/RL_FILT_A),
   否则负载 10→14 会被判成 10→12→14 */
#define RL_VOTE_N   10    /* 连续一致拍数(≈27ms) */
#define RL_LOCK_M   40    /* 切换后锁存拍数 */
#define RL_FILT_A   0.50f /* V/I 各自一阶低通系数(每拍), 越小越平滑 */

/* 负载量化: 按 RL_STEP 欧步进取整(就近取整), 检出值需落在 [RL_MIN, RL_MAX) 内 */
#define RL_STEP     2.0f  /* 量化步进(欧): 3欧→4欧, 1欧→2欧 */
#define RL_MIN      2.0f  /* 有效范围下限(含) */
#define RL_MAX      22.0f /* 有效范围上限(不含) */

#define EXPERIMENT_STEP_CURRENT  0

#if EXPERIMENT_STEP_CURRENT
#define STEP_LOW         2.5f
#define STEP_HIGH        1.5f
#define STEP_DURATION    1.0f
#define STEP_RL          14.0f   /* 阶跃实验固定负载(欧), 不做在线检测 */
static float32 step_sequence[] = { STEP_LOW, STEP_HIGH };
#define STEP_NUM  (sizeof(step_sequence) / sizeof(step_sequence[0]))
#endif

#define SYSTEM_READY    0
#define SYSTEM_RUNNING  1

volatile Uint16 system_state = SYSTEM_READY;
volatile Uint16 control_mode = CONTROL_MODE_CURRENT;

/* === Dual-output targets (matching paper SSTC) === */
float32 current_target = 1.5f;       /* yt[1] — current tracking */
float32 voltage_target = 20.0f;    /* = current * RL, 切负载时同步更新 */

/* ---- monitor ---- */
volatile Uint32  monitor_system_uptime     = 0;
volatile float32 monitor_global_Ub         = 0.0f;
volatile float32 monitor_global_iB         = 0.0f;
volatile float32 monitor_global_iB_filtered= 0.0f;
volatile float32 monitor_global_us         = 0.0f;
volatile float32 monitor_control_cycle     = 0.0f;    /* 整个控制周期耗时(微秒) */
extern volatile float32 monitor_mpcc_duty_cycle;
extern volatile float32 monitor_mpcc_us_ref;
extern volatile float32 monitor_mpcc_delta_duty;

/* 负载电阻检测监控 */
volatile float32 monitor_r_eff             = 0.0f;    /* 本拍原始计算电阻 voltage/current (欧) */
volatile float32 monitor_detected_RL       = BUCK_RL; /* 当前生效负载(取整+去抖后, 欧) */

/* === 数据导出用历史数组 (CCS Memory Browser 导出到 Excel) === */
#define LOG_N 100
volatile float32 monitor_sstc_time_us_hist[LOG_N];    /* SSTC 耗时历史(微秒) */
volatile float32 monitor_mpcc_qp_us_hist[LOG_N];      /* MPCC QP 耗时历史(微秒) */
volatile float32 monitor_control_cycle_hist[LOG_N];   /* 控制周期历史(微秒) */
volatile Uint16  log_index = 0;   /* 已记录点数 */
volatile Uint16  log_full  = 0;   /* =1 表示已存满 100 点 */

/* SSTC 运行时 RL 更新 (sstc.h) */
extern void SSTC_SetRL(float32 newRL);

void delay_ms(Uint32 ms)
{
    Uint32 i, j;
    for (i = 0; i < ms; i++)
        for (j = 0; j < 15000; j++)  asm(" NOP");
}

static float32 EstimateCycleTime(void) { return 0.001f; }

void main(void)
{
    float32 voltage, current, duty;
    float32 current_filtered = 0.0f;

#if EXPERIMENT_STEP_CURRENT
    Uint16 step_idx       = 0;
    float32 step_elapsed  = 0.0f;
    float32 cycle_time    = EstimateCycleTime();
    current_target        = step_sequence[0];
#endif

    InitSysCtrl();

    /* 将 ramfuncs 段(含 InitFlash)从 FLASH 拷贝到 RAM, 然后初始化 FLASH 等待周期 */
    memcpy(&RamfuncsRunStart, &RamfuncsLoadStart, (Uint32)&RamfuncsLoadEnd - (Uint32)&RamfuncsLoadStart);
    InitFlash();

    InitGpio();

    /* 启动 CpuTimer2 作自由运行计数器(150MHz), 测量控制周期耗时 */
    CpuTimer2Regs.TPR.all   = 0;
    CpuTimer2Regs.TPRH.all  = 0;
    CpuTimer2Regs.PRD.all   = 0xFFFFFFFF;
    CpuTimer2Regs.TCR.bit.TRB = 1;   /* 重载 */
    CpuTimer2Regs.TCR.bit.TSS = 0;   /* 启动 */

    MPCC_Init();
    MPCC_SetControlMode(control_mode);
    PID_Init();

#if CTL_MPC && EXPERIMENT_STEP_CURRENT
    /* 阶跃实验: 负载固定 STEP_RL, 初始化时就按固定阻值建模型(替代在线检测) */
    SSTC_SetRL(STEP_RL);
    MPCC_RecomputeModel(STEP_RL);
    monitor_detected_RL = STEP_RL;
#endif

    PWM_GPIO_Init();
    PWM_Init();
    ADC_Init();

    duty = 0.0f;
    PWM_UpdateDutyCycle(duty);
    PWM_Start();
    delay_ms(500);

    ADC_MeasureCurrentBias();

    duty = 0.1f;
    PWM_UpdateDutyCycle(duty);
    system_state = SYSTEM_RUNNING;

    while (1)
    {
        Uint32 t_start = CpuTimer2Regs.TIM.all;   /* 采样前读计数 */

        ADC_ReadBlocking(&voltage, &current);
        current_filtered = current;

#if EXPERIMENT_STEP_CURRENT
        step_elapsed += cycle_time;
        if (step_elapsed >= STEP_DURATION) {
            step_elapsed = 0.0f;
            step_idx++;
            if (step_idx >= STEP_NUM) step_idx = 0;
            current_target = step_sequence[step_idx];
        }
#endif

        float32 target = current_target;

#if CTL_MPC
#if EXPERIMENT_STEP_CURRENT
        /* 阶跃实验: 负载固定 STEP_RL, 不做在线检测 */
        if (current_filtered > 0.05f) monitor_r_eff = voltage / current_filtered;
        monitor_detected_RL = STEP_RL;
        voltage_target = current_target * STEP_RL;
#else
        /* 检测负载电阻(带去抖), 变化时更新 SSTC K 值和电压目标 */
        {
            static float32 detected_RL = BUCK_RL;   /* 当前生效负载 */
            static float32 candidate_RL = BUCK_RL;  /* 候选负载 */
            static Uint16  vote_count = 0;          /* 连续一致计数 */
            static Uint16  lock_count = 0;          /* 切换后锁存计数 */
            static float32 v_filt = 0.0f;           /* 电压一阶低通状态 */
            static float32 i_filt = 0.0f;           /* 电流一阶低通状态 */
            static Uint16  filt_init = 0;           /* 首拍用采样值初始化, 避免启动瞬态 */
            float32 r_eff;

            /* 先分别对 V、I 做一阶低通, 再相除, 避免单拍比值把噪声放大 */
            if (!filt_init) {
                v_filt = voltage;
                i_filt = current_filtered;
                filt_init = 1;
            } else {
                v_filt += RL_FILT_A * (voltage - v_filt);
                i_filt += RL_FILT_A * (current_filtered - i_filt);
            }

            if (i_filt > 0.05f) {
                r_eff = v_filt / i_filt;
                monitor_r_eff = r_eff;              /* 记录原始计算电阻(量化前) */
                /* 按 RL_STEP 就近量化, 超出 [RL_MIN,RL_MAX) 则保持原值 */
                if (r_eff >= RL_MIN && r_eff < RL_MAX) {
                    r_eff = RL_STEP * (float32)((Uint16)(r_eff / RL_STEP + 0.5f));
                } else {
                    r_eff = detected_RL;
                }
            } else {
                r_eff = detected_RL;
            }

            if (lock_count > 0) {
                lock_count--;                        /* 锁存期: 只倒计时, 不检测 */
            } else if (r_eff != detected_RL) {
                if (r_eff == candidate_RL) {
                    if (++vote_count >= RL_VOTE_N) {  /* 连续 N 拍一致才切换 */
                        detected_RL = candidate_RL;
                        SSTC_SetRL(detected_RL);          /* 重算稳态增益 K */
                        MPCC_RecomputeModel(detected_RL); /* 重算预测模型矩阵 */
                        vote_count = 0;
                        lock_count = RL_LOCK_M;           /* 切换后锁存 M 拍 */
                    }
                } else {
                    candidate_RL = r_eff;            /* 换候选, 重新计数 */
                    vote_count = 1;
                }
            } else {
                vote_count = 0;                      /* 回到当前值, 清零投票 */
                candidate_RL = detected_RL;
            }

            monitor_detected_RL = detected_RL;       /* 当前生效负载(去抖后) */
            voltage_target = current_target * detected_RL;
        }
#endif
        MPCC_Controller(current_target, voltage_target, voltage, current_filtered, &duty);
#else
        PID_Controller(target, current_filtered, &duty);
#endif
        PWM_UpdateDutyCycle(duty);

#if !CTL_MPC && PI_MATCH_MPC
        /* PI 模式: 忙等补齐到目标周期, 让控制周期与 MPC 一致(关掉: PI_MATCH_MPC=0) */
        {
            Uint32 target_ticks = (Uint32)(TARGET_CYCLE_US * 150.0f);
            while ((t_start - CpuTimer2Regs.TIM.all) < target_ticks) { asm(" NOP"); }
        }
#endif

        /* 测量本拍控制周期耗时(采样→PWM更新) */
        monitor_control_cycle = (float32)(t_start - CpuTimer2Regs.TIM.all) / 150.0f;   /* 150MHz: 1µs=150ticks */

        /* 记录到导出数组(各100点), 存满后置 log_full */
        if (log_index < LOG_N) {
#if CTL_MPC
            monitor_sstc_time_us_hist[log_index]       = monitor_sstc_time_us;
            monitor_mpcc_qp_us_hist[log_index]    = monitor_mpcc_qp_us;
#endif
            monitor_control_cycle_hist[log_index] = monitor_control_cycle;
            log_index++;
            if (log_index >= LOG_N) log_full = 1;
        }

        monitor_system_uptime++;
        monitor_global_Ub          = voltage;
        monitor_global_iB          = current;
        monitor_global_iB_filtered = current_filtered;
        monitor_global_us          = duty;
    }
}
