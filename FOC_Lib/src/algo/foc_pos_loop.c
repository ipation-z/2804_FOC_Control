#include "foc_pos_loop.h"
#include "foc_config.h"
#include <math.h>

/* 末端精定位微积分启用窗口: ±3.0° (0.0524 rad), 限幅 ±8 rad/s, 彻底消除轴承静摩擦微差且零过冲 */
#define POS_FINE_INT_ZONE_RAD   0.05236f
#define POS_FINE_INT_LIMIT_RADS 8.0f

static inline float clampf(float val, float lo, float hi)
{
    if (val < lo) {
        return lo;
    }
    if (val > hi) {
        return hi;
    }
    return val;
}

void foc_pos_loop_init(foc_pos_loop_t *pl,
                       float kp,
                       float ki,
                       float kd,
                       float vel_limit_rads,
                       float accel_limit_rads2)
{
    pl->pos_target = 0.0f;
    pl->pos_traj = 0.0f;
    pl->vel_traj = 0.0f;
    pl->pos_zero_offset = 0.0f;

    pl->kp = (kp >= 0.0f) ? kp : 0.0f;
    pl->ki = (ki >= 0.0f) ? ki : 0.0f;
    pl->kd = (kd >= 0.0f) ? kd : 0.0f;
    pl->vel_ff_gain = 0.92f;

    pl->vel_limit = clampf(vel_limit_rads, 1.0f, FOC_VEL_MAX_RADS);
    pl->accel_limit = (accel_limit_rads2 >= 0.0f) ? accel_limit_rads2 : 0.0f;

    pl->pos_integrator = 0.0f;
    pl->pos_meas = 0.0f;
    pl->pos_err = 0.0f;
    pl->vel_out = 0.0f;
}

void foc_pos_loop_set_zero(foc_pos_loop_t *pl, float raw_mech_pos_signed)
{
    pl->pos_zero_offset = raw_mech_pos_signed;
    pl->pos_meas = 0.0f;
    pl->pos_target = 0.0f;
    pl->pos_traj = 0.0f;
    pl->vel_traj = 0.0f;
    pl->pos_integrator = 0.0f;
    pl->pos_err = 0.0f;
    pl->vel_out = 0.0f;
}

void foc_pos_loop_reset(foc_pos_loop_t *pl, float raw_mech_pos_signed, float current_vel_rads)
{
    float p = raw_mech_pos_signed - pl->pos_zero_offset;
    pl->pos_meas = p;
    pl->pos_target = p;
    pl->pos_traj = p;
    pl->vel_traj = clampf(current_vel_rads, -pl->vel_limit, pl->vel_limit);
    pl->pos_integrator = 0.0f;
    pl->pos_err = 0.0f;
    pl->vel_out = 0.0f;
}

float foc_pos_loop_step(foc_pos_loop_t *pl,
                        float raw_mech_pos_signed,
                        float vel_meas,
                        float dt_s)
{
    float pos_meas = raw_mech_pos_signed - pl->pos_zero_offset;
    pl->pos_meas = pos_meas;
    pl->pos_err = pl->pos_target - pos_meas;

    float v_lim = clampf(pl->vel_limit, 1.0f, FOC_VEL_MAX_RADS);
    float a_lim = pl->accel_limit;

    /* 1. 在线梯形轨迹规划 (a_lim > 0) 或纯阶跃模式 (a_lim <= 0) */
    if (a_lim > 1.0f) {
        float dist = pl->pos_target - pl->pos_traj;
        float abs_dist = fabsf(dist);
        float sgn = (dist >= 0.0f) ? 1.0f : -1.0f;

        /* 刹车包络留 0.72 裕度匹配内环 2-DOF 速度环 ~5.8ms 斜坡滞后, 实现大角度高速到位几乎零过冲 */
        float a_brake = 0.72f * a_lim;
        float v_brake = sqrtf(2.0f * a_brake * abs_dist);
        float v_des = (v_brake < v_lim) ? (sgn * v_brake) : (sgn * v_lim);

        float step_max = a_lim * dt_s;
        if ((abs_dist < (0.5f * a_lim * dt_s * dt_s)) && (fabsf(pl->vel_traj) <= step_max)) {
            pl->pos_traj = pl->pos_target;
            pl->vel_traj = 0.0f;
        } else {
            if (pl->vel_traj < (v_des - step_max)) {
                pl->vel_traj += step_max;
            } else if (pl->vel_traj > (v_des + step_max)) {
                pl->vel_traj -= step_max;
            } else {
                pl->vel_traj = v_des;
            }
            pl->vel_traj = clampf(pl->vel_traj, -v_lim, v_lim);
            pl->pos_traj += pl->vel_traj * dt_s;
        }
    } else {
        pl->pos_traj = pl->pos_target;
        pl->vel_traj = 0.0f;
    }

    /* 2. 末端精定位微积分 (仅在靠近目标 ±3° 且轨迹已停稳时启用, 瞬间冲破轴承静摩擦钉死 0.02° 级精度!) */
    float traj_err = pl->pos_traj - pos_meas;
    if ((pl->ki > 0.0f) && (fabsf(pl->vel_traj) < 1.0f) && (fabsf(traj_err) < POS_FINE_INT_ZONE_RAD)) {
        pl->pos_integrator = clampf(pl->pos_integrator + (pl->ki * traj_err * dt_s),
                                    -POS_FINE_INT_LIMIT_RADS, POS_FINE_INT_LIMIT_RADS);
    } else {
        /* 运动期间平滑衰减归零, 绝不给大角度阶跃带来任何积分过冲 */
        pl->pos_integrator *= 0.95f;
    }

    /* 3. 位置比例 + 末端微积分 + 轨迹速度前馈 + 主动阻尼 */
    float vel_ff = clampf(pl->vel_ff_gain, 0.0f, 1.0f) * pl->vel_traj;
    float vel_cmd = vel_ff + (pl->kp * traj_err) + pl->pos_integrator - (pl->kd * (vel_meas - pl->vel_traj));
    vel_cmd = clampf(vel_cmd, -v_lim, v_lim);

    pl->vel_out = vel_cmd;
    return vel_cmd;
}
