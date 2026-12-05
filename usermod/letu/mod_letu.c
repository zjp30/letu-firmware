// usermod/letu/mod_letu.c
// LetuRobot ESP32-S3 的 letu 模块。
//
// 结构：
//   core 0  letu_sensor_task  固定 5ms 一拍：编码器(PCNT 轮询) + 8 路光电 + MPU6050
//                            -> 写一份带序号锁的快照
//   core 1  MicroPython VM  |  Python 侧只读快照，单次调用几个 us
//
// 历史：Core1 上跑 VM 是 MicroPython esp32 端口的默认（MP_TASK_COREID=1），
// 所以采样任务钉在 core0，避免和 VM 抢同一个核。
#include "py/runtime.h"
#include "py/obj.h"
#include "py/mpstate.h"
#include "py/nlr.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/pcnt.h"
#include "driver/i2c.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_attr.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#if __has_include("freertos/idf_additions.h")
#include "freertos/idf_additions.h"   // IDF 5.1+：xTaskCreatePinnedToCore 在这里
#endif

/* ---------------- 板级参数 ---------------- */
#define PWM_FREQ_HZ     5000        // 与 Arduino-ESP32 2.0.x 的 analogWrite 默认（ledcSetup 5000,8）一致
#define PWM_BITS        LEDC_TIMER_8_BIT
#define PWM_MAX         255

static const int M_IN1[4] = {5, 7, 21, 11};
static const int M_IN2[4] = {6, 38, 10, 12};
static bool  s_dir[4]  = {true, true, true, true};
static int   s_four_wheel = 0;   /* 0=两驱（默认，与 C 化前一致，只驱动 M1/M2）；1=麦轮四驱 */
static int8_t s_ch[4][2] = {{-1, -1}, {-1, -1}, {-1, -1}, {-1, -1}};
static int s_dbg[6] = {0, 0, 0, 0, 0, 0};

static void pwm_init_once(void)
{
    if (s_ch[0][0] >= 0) return;

    ledc_timer_config_t tim = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = PWM_BITS,
        .timer_num       = LEDC_TIMER_0,
        .freq_hz         = PWM_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    s_dbg[0] = (int)ledc_timer_config(&tim);

    int ch = 0;
    for (int m = 0; m < 4; m++) {
        for (int k = 0; k < 2; k++) {
            int pin = (k == 0) ? M_IN1[m] : M_IN2[m];
            ledc_channel_config_t ccfg = {
                .gpio_num   = pin,
                .speed_mode = LEDC_LOW_SPEED_MODE,
                .channel    = (ledc_channel_t)ch,
                .intr_type  = LEDC_INTR_DISABLE,
                .timer_sel  = LEDC_TIMER_0,
                .duty       = 0,
                .hpoint     = 0,
            };
            int err = (int)ledc_channel_config(&ccfg);
            if (ch == 0) s_dbg[1] = err;
            if (ch == 7) s_dbg[2] = err;
            s_ch[m][k] = (int8_t)ch;
            ch++;
        }
    }
}

static void pwm_write(int ch, int duty)
{
    if (ch < 0) return;
    if (duty < 0) duty = 0;
    if (duty > PWM_MAX) duty = PWM_MAX;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)ch, (uint32_t)duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)ch);
}

/* 与原库 LetuMotorRun::motorControl 完全一致：pwm = abs(spd)*255/100，
 * forward = baseDirections ^ (speed>0)，speed==0 时两路全 255（刹车）。 */
static int s_dead = 20;   /* 起步速度补偿，与 Python /motor_tune.json 的 dead 一致 */

/* use_dead=1：正常运动（起步补偿，推得动低速）；use_dead=0：闭环 PWM 直出，
 * 不做死区抬升，避免陀螺仪/差速转向在收尾段被 20% 的补偿力顶过头来回振荡。 */
static void motor_apply_ex(int no, int speed, int use_dead)
{
    if (no < 1 || no > 4) return;
    pwm_init_once();   /* C 闭环不经过 letu.motor，这里必须自己保证 LEDC 已配置 */
    if (use_dead && speed != 0 && s_dead > 0) {
        int a = speed < 0 ? -speed : speed;
        if (a < s_dead) a = s_dead;
        speed = speed < 0 ? -a : a;
    }
    if (speed > 100) speed = 100;
    if (speed < -100) speed = -100;

    const int idx = no - 1;
    const int pwm = (speed < 0 ? -speed : speed) * PWM_MAX / 100;
    const bool fwd = s_dir[idx] ^ (speed > 0);

    if (speed == 0) {
        pwm_write(s_ch[idx][0], PWM_MAX);
        pwm_write(s_ch[idx][1], PWM_MAX);
        return;
    }
    if (fwd) {
        pwm_write(s_ch[idx][0], PWM_MAX);
        pwm_write(s_ch[idx][1], PWM_MAX - pwm);
    } else {
        pwm_write(s_ch[idx][0], PWM_MAX - pwm);
        pwm_write(s_ch[idx][1], PWM_MAX);
    }
}

static void motor_apply(int no, int speed)
{
    motor_apply_ex(no, speed, 1);
}

static mp_obj_t letu_motor(mp_obj_t no_in, mp_obj_t spd_in)
{
    pwm_init_once();
    motor_apply((int)mp_obj_get_int(no_in), (int)mp_obj_get_int(spd_in));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(letu_motor_obj, letu_motor);

/* letu.dead([v]) 查询/设置起步补偿（0 关闭） */
static mp_obj_t letu_dead(size_t n_args, const mp_obj_t *a)
{
    if (n_args > 0) {
        s_dead = (int)mp_obj_get_int(a[0]);
        if (s_dead < 0) s_dead = 0;
        if (s_dead > 40) s_dead = 40;
    }
    return mp_obj_new_int(s_dead);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_dead_obj, 0, 1, letu_dead);

static mp_obj_t letu_pwminfo(void)
{
    pwm_init_once();
    int d0 = (s_ch[0][0] >= 0) ? (int)ledc_get_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)s_ch[0][0]) : -1;
    int d1 = (s_ch[0][1] >= 0) ? (int)ledc_get_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)s_ch[0][1]) : -1;
    mp_obj_t t[5] = {
        mp_obj_new_int(s_dbg[0]), mp_obj_new_int(s_dbg[1]), mp_obj_new_int(s_dbg[2]),
        mp_obj_new_int(d0), mp_obj_new_int(d1),
    };
    return mp_obj_new_tuple(5, t);
}
static MP_DEFINE_CONST_FUN_OBJ_0(letu_pwminfo_obj, letu_pwminfo);

static mp_obj_t letu_run12(mp_obj_t l_in, mp_obj_t r_in)
{
    pwm_init_once();
    motor_apply(1, (int)mp_obj_get_int(l_in));
    motor_apply(2, (int)mp_obj_get_int(r_in));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(letu_run12_obj, letu_run12);

static mp_obj_t letu_stop(void)
{
    pwm_init_once();
    for (int m = 0; m < 4; m++) {
        pwm_write(s_ch[m][0], 0);
        pwm_write(s_ch[m][1], 0);
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(letu_stop_obj, letu_stop);

static mp_obj_t letu_dir(mp_obj_t no_in, mp_obj_t fwd_in)
{
    int no = (int)mp_obj_get_int(no_in);
    if (no < 1 || no > 4) mp_raise_ValueError(MP_ERROR_TEXT("motor 1..4"));
    s_dir[no - 1] = mp_obj_get_int(fwd_in) != 0;
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(letu_dir_obj, letu_dir);

/* 四驱/两驱切换：1=麦轮四驱（默认），0=两驱（只有 M1/M2）。
 * encoder.SetFourWheel() 会同步调它；C 里所有闭环都按这个开关决定驱动几路。 */
static mp_obj_t letu_four_wheel(mp_obj_t on_in)
{
    s_four_wheel = mp_obj_get_int(on_in) ? 1 : 0;
    return mp_obj_new_int(s_four_wheel);
}
static MP_DEFINE_CONST_FUN_OBJ_1(letu_four_wheel_obj, letu_four_wheel);

static mp_obj_t letu_blink(mp_obj_t pin_in, mp_obj_t cnt_in, mp_obj_t ms_in)
{
    int pin = (int)mp_obj_get_int(pin_in);
    int cnt = (int)mp_obj_get_int(cnt_in);
    int ms  = (int)mp_obj_get_int(ms_in);

    gpio_set_direction(pin, GPIO_MODE_OUTPUT);
    for (int i = 0; i < cnt; i++) {
        gpio_set_level(pin, 1);
        vTaskDelay(pdMS_TO_TICKS(ms / 2));
        gpio_set_level(pin, 0);
        vTaskDelay(pdMS_TO_TICKS(ms / 2));
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_3(letu_blink_obj, letu_blink);

/* ================= 编码器 =================
 * 硬件：MOTOR 编码器 A/B = {13,14}{15,16}{36,35}{40,39}，x4 解码，1040 counts/圈。
 * 首选 PCNT 硬件计数（core0 任务每 5ms 读数并清零，不用中断）。
 * 兜底：GPIO 双边沿 + 四倍频状态表（已验证精度够，保留作为 pcnt 不可用时的回退）。
 */
#define ENC_N 4

static const int ENC_A[4] = {13, 15, 36, 40};
static const int ENC_B[4] = {14, 16, 35, 39};

static volatile int32_t s_enc[4] = {0, 0, 0, 0};      /* ISR 路径累加器 */
static int8_t s_enc_sign[4] = {1, 1, 1, 1};
static bool s_enc_ready = false;
static int s_enc_dbg[3] = {0, 0, 0};
static volatile int32_t s_hits[8] = {0, 0, 0, 0, 0, 0, 0, 0};
static int s_add_err[8] = {0, 0, 0, 0, 0, 0, 0, 0};
static volatile uint8_t s_prev[4] = {0, 0, 0, 0};

/* ---- PCNT 轮询（无中断）----
 * 满速 100% 实测约 89k counts/s -> 5ms 内最多 ~450，离 ±32767 差两个数量级，
 * 每拍读完清零即可，永远不会溢出，也不需要溢出中断。
 */
static int s_pcnt_err[4] = {0x7fffffff, 0x7fffffff, 0x7fffffff, 0x7fffffff};
static bool s_pcnt_ok = false;
static int32_t s_pcnt_last[4] = {0, 0, 0, 0};   /* 上次读到的计数器值（不清零，只在接近限值时清） */
#define PCNT_H_LIM_V  32000
#define PCNT_L_LIM_V  (-32000)
#define PCNT_CLEAR_TH 20000     /* 超过这个绝对值才清零：满速 5ms 约 450，20ms 也不到 1800，余量足够 */

static bool pcnt_poll_setup(void)
{
    for (int i = 0; i < ENC_N; i++) {
        pcnt_unit_t u = (pcnt_unit_t)i;
        gpio_set_pull_mode((gpio_num_t)ENC_A[i], GPIO_PULLUP_ONLY);
        gpio_set_pull_mode((gpio_num_t)ENC_B[i], GPIO_PULLUP_ONLY);

        pcnt_config_t c0 = {
            .pulse_gpio_num = ENC_A[i],
            .ctrl_gpio_num  = ENC_B[i],
            .lctrl_mode = PCNT_MODE_KEEP,
            .hctrl_mode = PCNT_MODE_REVERSE,
            .pos_mode   = PCNT_COUNT_INC,
            .neg_mode   = PCNT_COUNT_DEC,
            .unit    = u,
            .channel = PCNT_CHANNEL_0,
        };
        c0.counter_h_lim = PCNT_H_LIM_V;
        c0.counter_l_lim = PCNT_L_LIM_V;
        esp_err_t e = pcnt_unit_config(&c0);
        if (e != ESP_OK) { s_pcnt_err[i] = (int)e; return false; }

        pcnt_config_t c1 = c0;
        c1.pulse_gpio_num = ENC_B[i];
        c1.ctrl_gpio_num  = ENC_A[i];
        c1.pos_mode = PCNT_COUNT_DEC;
        c1.neg_mode = PCNT_COUNT_INC;
        c1.channel = PCNT_CHANNEL_1;
        e = pcnt_unit_config(&c1);
        if (e != ESP_OK) { s_pcnt_err[i] = (int)e; return false; }

        pcnt_set_filter_value(u, 100);      /* ~1.25us 毛刺滤波 */
        pcnt_filter_enable(u);

        pcnt_counter_pause(u);
        pcnt_counter_clear(u);
        pcnt_counter_resume(u);
        s_pcnt_err[i] = 0;
        s_pcnt_last[i] = 0;
    }
    return true;
}

/* 标准四倍频状态表：下标 = (上一状态 << 2) | 当前状态 */
static const int8_t QDEC[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0,
};

static void IRAM_ATTR enc_isr(void *arg)
{
    int slot = (int)(intptr_t)arg;
    int idx = slot >> 1;
    s_hits[slot]++;
    uint8_t now = (uint8_t)((gpio_get_level(ENC_A[idx]) << 1) | gpio_get_level(ENC_B[idx]));
    uint8_t prev = s_prev[idx];
    if (now != prev) {
        s_enc[idx] += QDEC[(prev << 2) | now] * s_enc_sign[idx];
        s_prev[idx] = now;
    }
}

static void enc_isr_setup(void)
{
    s_enc_dbg[0] = (int)gpio_install_isr_service(0);
    for (int i = 0; i < ENC_N; i++) {
        gpio_config_t io = {
            .pin_bit_mask = (1ULL << ENC_A[i]) | (1ULL << ENC_B[i]),
            .mode         = GPIO_MODE_INPUT,
            .pull_up_en   = GPIO_PULLUP_ENABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type    = GPIO_INTR_ANYEDGE,
        };
        gpio_config(&io);
        int ea = (int)gpio_isr_handler_add(ENC_A[i], enc_isr, (void *)(intptr_t)(i * 2));
        int eb = (int)gpio_isr_handler_add(ENC_B[i], enc_isr, (void *)(intptr_t)(i * 2 + 1));
        s_add_err[i * 2] = ea;
        s_add_err[i * 2 + 1] = eb;
        s_prev[i] = (uint8_t)((gpio_get_level(ENC_A[i]) << 1) | gpio_get_level(ENC_B[i]));
        if (i == 0) { s_enc_dbg[1] = ea; s_enc_dbg[2] = eb; }
    }
}

/* letu.enc_shadow(1)：在 PCNT 工作的同时，把 GPIO 双边沿 ISR 也挂上，
 * 两套解码数同一组引脚。用来交叉验证 PCNT 有没有丢数（ISR 只会少算，不会多算）：
 *   pcnt == isr  -> 两者都对，读数可信
 *   pcnt >  isr  -> ISR 被中断延迟丢了边沿（PCNT 更可信）
 *   pcnt <  isr  -> PCNT 配置有问题
 */
static bool s_shadow_on = false;

static void enc_init_once(void);   /* 定义在后面 */

static mp_obj_t letu_enc_shadow(mp_obj_t on_in)
{
    if (mp_obj_get_int(on_in)) {
        if (!s_shadow_on) {
            s_shadow_on = true;
            enc_init_once();
            if (s_pcnt_ok) enc_isr_setup();
            for (int i = 0; i < ENC_N; i++) s_enc[i] = 0;
        }
    }
    return mp_obj_new_int(s_shadow_on ? 1 : 0);
}
static MP_DEFINE_CONST_FUN_OBJ_1(letu_enc_shadow_obj, letu_enc_shadow);

static mp_obj_t letu_enc_shadow4(void)
{
    mp_obj_t r[4];
    for (int i = 0; i < 4; i++) r[i] = mp_obj_new_int((mp_int_t)s_enc[i]);
    return mp_obj_new_tuple(4, r);
}
static MP_DEFINE_CONST_FUN_OBJ_0(letu_enc_shadow4_obj, letu_enc_shadow4);

/* ================= 光电 ADC =================
 * A 组 GPIO1/2/3/4 = ADC1_CH0..3，B 组 GPIO17/18/19/20 = ADC2_CH6..9。
 * ADC2 与 WiFi 共用，oneshot 驱动内部走仲裁。
 */
static adc_oneshot_unit_handle_t s_adc1 = NULL;
static adc_oneshot_unit_handle_t s_adc2 = NULL;
static int s_adc_err[2] = {0x7fffffff, 0x7fffffff};
static int s_adc_cfg[2][10];
static bool s_adc_ready = false;

static const int SENSOR_PIN_A[4] = {1, 2, 3, 4};
static const int SENSOR_PIN_B[4] = {17, 18, 19, 20};

static bool sensor_map(int group, int id, adc_unit_t *unit, adc_channel_t *ch)
{
    if (id < 0 || id > 3) return false;
    int pin = (group == 1) ? SENSOR_PIN_B[id] : SENSOR_PIN_A[id];
    if (pin >= 1 && pin <= 10) {
        *unit = ADC_UNIT_1;
        *ch = (adc_channel_t)(pin - 1);
        return true;
    }
    if (pin >= 11 && pin <= 20) {
        *unit = ADC_UNIT_2;
        *ch = (adc_channel_t)(pin - 11);
        return true;
    }
    return false;
}

static adc_oneshot_unit_handle_t adc_handle(int unit)
{
    return (unit == ADC_UNIT_1) ? s_adc1 : s_adc2;
}

static bool adc_chan_ready(int group, int id, adc_oneshot_unit_handle_t *h, adc_channel_t *out)
{
    adc_unit_t unit;
    adc_channel_t ch;
    if (!sensor_map(group, id, &unit, &ch)) return false;
    adc_oneshot_unit_handle_t hh = adc_handle(unit);
    if (hh == NULL) return false;
    int u = (unit == ADC_UNIT_1) ? 0 : 1;
    int c = (int)ch;
    if (c < 0 || c > 9) return false;
    if (!s_adc_cfg[u][c]) {
        adc_oneshot_chan_cfg_t cc = {
            .atten    = ADC_ATTEN_DB_12,
            .bitwidth = ADC_BITWIDTH_12,
        };
        if (adc_oneshot_config_channel(hh, ch, &cc) != ESP_OK) return false;
        s_adc_cfg[u][c] = 1;
    }
    *h = hh;
    *out = ch;
    return true;
}

static void adc_init_once(void)
{
    if (s_adc_ready) return;
    s_adc_ready = true;
    adc_oneshot_unit_init_cfg_t c1 = {
        .unit_id  = ADC_UNIT_1,
        .clk_src  = ADC_RTC_CLK_SRC_DEFAULT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    s_adc_err[0] = (int)adc_oneshot_new_unit(&c1, &s_adc1);
    adc_oneshot_unit_init_cfg_t c2 = c1;
    c2.unit_id = ADC_UNIT_2;
    s_adc_err[1] = (int)adc_oneshot_new_unit(&c2, &s_adc2);

    /* 8 路一次性配好，之后采样任务里就只读不配（避免和 Python 竞争配置） */
    for (int g = 0; g < 2; g++) {
        for (int i = 0; i < 4; i++) {
            adc_oneshot_unit_handle_t h;
            adc_channel_t ch;
            adc_chan_ready(g, i, &h, &ch);
        }
    }
}

static int adc_raw(int group, int id)
{
    adc_oneshot_unit_handle_t h;
    adc_channel_t ch;
    if (!adc_chan_ready(group, id, &h, &ch)) return -1;
    int raw = 0;
    if (adc_oneshot_read(h, ch, &raw) != ESP_OK) return -1;
    return raw;
}

/* letu.adc(id, [group]) -> 原库 GetLightVal 里的“11 次采样 + 排序 + 中间 5 个加权”
 * 保留这个口子是为了标定/对标；实时控制请用 letu.light()（走 5ms 快照）。 */
static mp_obj_t letu_adc(size_t n_args, const mp_obj_t *args)
{
    if (n_args < 1) mp_raise_ValueError(MP_ERROR_TEXT("adc(id, group=0)"));
    int id = (int)mp_obj_get_int(args[0]);
    int group = (n_args > 1) ? (int)mp_obj_get_int(args[1]) : 0;
    if (id < 0 || id > 3) mp_raise_ValueError(MP_ERROR_TEXT("id 0..3"));

    adc_init_once();
    int vals[11];
    for (int i = 0; i < 11; i++) {
        int v = adc_raw(group, id);
        if (v < 0) return mp_obj_new_int(-1);
        vals[i] = v;
    }
    for (int i = 0; i < 10; i++)
        for (int j = 0; j < 10 - i; j++)
            if (vals[j] > vals[j + 1]) { int t = vals[j]; vals[j] = vals[j + 1]; vals[j + 1] = t; }

    const float w[5] = {0.1f, 0.2f, 0.4f, 0.2f, 0.1f};
    float acc = 0.0f;
    for (int i = 0; i < 5; i++) acc += (float)vals[3 + i] * w[i];
    return mp_obj_new_int((mp_int_t)(acc + 0.5f));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_adc_obj, 1, 2, letu_adc);

static mp_obj_t letu_adc_err(void)
{
    adc_init_once();
    mp_obj_t r[2] = { mp_obj_new_int(s_adc_err[0]), mp_obj_new_int(s_adc_err[1]) };
    return mp_obj_new_tuple(2, r);
}
static MP_DEFINE_CONST_FUN_OBJ_0(letu_adc_err_obj, letu_adc_err);

/* ================= 快照（采样任务写 / Python 读） ================= */
#define SENSOR_PERIOD_MS  5
#define LIGHT_N           8      /* A0..A3, B0..B3 */
#define LIGHT_HIST        3      /* 中值窗口：3 点取中间（7 点延迟太大） */

typedef struct {
    int64_t enc[4];
    int16_t light[LIGHT_N];      /* 5 点中值滤波后的原始值，0..4095 */
    int16_t light_raw[LIGHT_N];  /* 本拍瞬时值，诊断用 */
    float   yaw;                 /* 已按 invert 处理，度 */
    float   gz, gx, gy;          /* deg/s，已去零偏 + invert */
    float   ax, ay, az;          /* g */
    float   temp;                /* 摄氏度 */
    uint8_t gyro_ok;
} letu_snap_t;

static letu_snap_t s_snap;
static portMUX_TYPE s_snap_mux = portMUX_INITIALIZER_UNLOCKED;

static volatile int64_t s_enc_acc[4] = {0, 0, 0, 0};
static int16_t s_l_hist[LIGHT_N][LIGHT_HIST];
static uint8_t s_l_pos[LIGHT_N];
static bool s_l_filled[LIGHT_N];

static volatile int s_light_filter = 1;   /* 1=中值滤波 0=无滤波，由 letu.light_filter() 改 */
static bool     s_task_started = false;
static volatile uint32_t s_loops = 0;
static volatile int32_t  s_jitter_max_us = 0;
static volatile uint32_t s_work_max_us = 0;
static volatile uint32_t s_mpu_err = 0;

/* ================= MPU6050 =================
 * 总线：和 OLED 共用 I2C0（SDA=8 / SCL=9），由 menu.py 的 machine.I2C(0) 建立。
 * 这里只用 legacy driver/i2c.h 的 cmd_begin，不 install、不 param_config，
 * 因此不会破坏显示，也不会和 MicroPython 的驱动冲突。
 * cmd_begin 内部有 per-port 互斥，跨核并发安全。
 */
#define MPU_ADDR        0x68
#define MPU_REG_SMPLRT  0x19
#define MPU_REG_CONFIG  0x1A
#define MPU_REG_GYROCFG 0x1B
#define MPU_REG_ACCCFG  0x1C
#define MPU_REG_PWR     0x6B
#define MPU_REG_WHOAMI  0x75
#define MPU_REG_ACCEL   0x3B

static bool  s_gyro_ok = false;
static int   s_gyro_err = 0;       /* init 失败时的 i2c 错误码 */
static int   s_last_i2c_err = 0;   /* 最近一次 cmd_begin 返回码 */
static uint8_t s_gyro_who = 0;
static bool  s_gz_inv = true;      /* true=倒置(yaw=+raw，本车默认) / false=正装(yaw=-raw)，与 /gyro_flip.txt 一致 */
static float s_gbias[3] = {0.0f, 0.0f, 0.0f};
static float s_yaw_raw = 0.0f;     /* 未 invert 的积分角 */
static int64_t s_mpu_last_us = 0;
static bool  s_auto_bias = true;
static uint32_t s_yaw_save_ms = 0;

/* yaw 值落 flash：断电重启后接着用，屏幕和米思齐程序读到的是同一个数 */
static void yaw_save_file(float v)
{
    FILE *f = fopen("/yaw.txt", "w");
    if (f == NULL) return;
    char buf[24];
    int n = snprintf(buf, sizeof(buf), "%.2f", (double)v);
    if (n > 0) fwrite(buf, 1, (size_t)n, f);
    fclose(f);
}

static void yaw_load_file(void)
{
    FILE *f = fopen("/yaw.txt", "r");
    if (f == NULL) return;
    char buf[24];
    int n = (int)fread(buf, 1, sizeof(buf) - 1, f);
    fclose(f);
    if (n <= 0) return;
    buf[n] = 0;
    float v = (float)atof(buf);
    s_yaw_raw = s_gz_inv ? v : -v;      /* s_yaw_raw 是未 invert 的积分角 */
    s_snap.yaw = v;
}
static int32_t s_still_ms = 0;

static bool mpu_write_reg(uint8_t reg, uint8_t val)
{
    i2c_cmd_handle_t c = i2c_cmd_link_create();
    i2c_master_start(c);
    i2c_master_write_byte(c, (MPU_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(c, reg, true);
    i2c_master_write_byte(c, val, true);
    i2c_master_stop(c);
    esp_err_t e = i2c_master_cmd_begin(I2C_NUM_0, c, pdMS_TO_TICKS(20));
    i2c_cmd_link_delete(c);
    s_last_i2c_err = (int)e;
    return e == ESP_OK;
}

static bool mpu_burst(uint8_t reg, uint8_t *buf, int n)
{
    if (n < 1) return false;
    i2c_cmd_handle_t c = i2c_cmd_link_create();
    i2c_master_start(c);
    i2c_master_write_byte(c, (MPU_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(c, reg, true);
    i2c_master_start(c);
    i2c_master_write_byte(c, (MPU_ADDR << 1) | I2C_MASTER_READ, true);
    if (n > 1) i2c_master_read(c, buf, n - 1, I2C_MASTER_ACK);
    i2c_master_read(c, buf + n - 1, 1, I2C_MASTER_NACK);
    i2c_master_stop(c);
    esp_err_t e = i2c_master_cmd_begin(I2C_NUM_0, c, pdMS_TO_TICKS(20));
    i2c_cmd_link_delete(c);
    s_last_i2c_err = (int)e;
    return e == ESP_OK;
}

/* letu.i2c_probe([addr=0x68]) -> (addr_only_err, whoami_err, whoami_val)
 * 用来分清两件事：
 *   addr_only_err == 259 (ESP_ERR_INVALID_STATE) -> legacy 驱动没装（MicroPython 用的是新驱动）
 *   addr_only_err == 0   但 whoami 失败          -> 器件没响应（接线/供电）
 */
static mp_obj_t letu_i2c_probe(size_t n_args, const mp_obj_t *args)
{
    int addr = (n_args > 0) ? (int)mp_obj_get_int(args[0]) : MPU_ADDR;
    uint8_t val = 0;

    i2c_cmd_handle_t c = i2c_cmd_link_create();
    i2c_master_start(c);
    i2c_master_write_byte(c, (addr << 1) | I2C_MASTER_WRITE, true);
    i2c_master_stop(c);
    esp_err_t e1 = i2c_master_cmd_begin(I2C_NUM_0, c, pdMS_TO_TICKS(20));
    i2c_cmd_link_delete(c);

    esp_err_t e2 = (esp_err_t)0x7fffffff;
    uint8_t reg = 0x75;
    if (e1 == ESP_OK) {
        i2c_cmd_handle_t d = i2c_cmd_link_create();
        i2c_master_start(d);
        i2c_master_write_byte(d, (addr << 1) | I2C_MASTER_WRITE, true);
        i2c_master_write_byte(d, reg, true);
        i2c_master_start(d);
        i2c_master_write_byte(d, (addr << 1) | I2C_MASTER_READ, true);
        i2c_master_read(d, &val, 1, I2C_MASTER_NACK);
        i2c_master_stop(d);
        e2 = i2c_master_cmd_begin(I2C_NUM_0, d, pdMS_TO_TICKS(20));
        i2c_cmd_link_delete(d);
    }
    s_last_i2c_err = (int)e1;
    mp_obj_t r[3] = { mp_obj_new_int((mp_int_t)e1), mp_obj_new_int((mp_int_t)e2), mp_obj_new_int(val) };
    return mp_obj_new_tuple(3, r);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_i2c_probe_obj, 0, 1, letu_i2c_probe);

/* 读 14 字节原始数据：[ax,ay,az,temp,gx,gy,gz]，大端 */
static bool mpu_fetch(int16_t out[7])
{
    uint8_t b[14];
    if (!mpu_burst(MPU_REG_ACCEL, b, 14)) return false;
    for (int i = 0; i < 7; i++) out[i] = (int16_t)((b[i * 2] << 8) | b[i * 2 + 1]);
    return true;
}

/* 采样任务里每拍调用一次：读取 + 去零偏 + 积分 yaw */
static void mpu_step(int64_t now_us)
{
    int16_t r[7];
    if (!mpu_fetch(r)) { s_mpu_err++; return; }

    float gx = (float)r[4] / 131.0f;     /* ±250 dps，131 LSB/dps（原库 begin() 默认） */
    float gy = (float)r[5] / 131.0f;
    float gz = (float)r[6] / 131.0f;
    float ax = (float)r[0] / 16384.0f;   /* ±2g */
    float ay = (float)r[1] / 16384.0f;
    float az = (float)r[2] / 16384.0f;
    float tp = ((float)r[3] + 12412.0f) / 340.0f;

    /* 静止时慢修零偏：压住温漂（长距离直行不跑偏主要靠这条） */
    if (s_auto_bias) {
        float dx = gx - s_gbias[0], dy = gy - s_gbias[1], dz = gz - s_gbias[2];
        if (fabsf(dx) < 1.5f && fabsf(dy) < 1.5f && fabsf(dz) < 1.5f) {
            s_still_ms += SENSOR_PERIOD_MS;
            if (s_still_ms > 500) {
                s_gbias[0] += 0.05f * dx;
                s_gbias[1] += 0.05f * dy;
                s_gbias[2] += 0.05f * dz;
            }
        } else {
            s_still_ms = 0;
        }
    }

    float dt = (float)(now_us - s_mpu_last_us) * 1e-6f;
    s_mpu_last_us = now_us;
    if (dt > 0.0f && dt < 0.2f) {
        s_yaw_raw += (gz - s_gbias[2]) * dt;   /* 与原库一致：angleZ 只做陀螺积分 */
    }

    s_snap.gz = s_gz_inv ? (gz - s_gbias[2]) : -(gz - s_gbias[2]);
    s_snap.gx = s_gz_inv ? (gx - s_gbias[0]) : -(gx - s_gbias[0]);
    s_snap.gy = s_gz_inv ? (gy - s_gbias[1]) : -(gy - s_gbias[1]);
    s_snap.yaw  = s_gz_inv ? s_yaw_raw : -s_yaw_raw;
    s_snap.ax = ax; s_snap.ay = ay; s_snap.az = az;
    s_snap.temp = tp;
    s_snap.gyro_ok = 1;

    /* 每 5 秒把 yaw 落一次 flash（写得很小，littlefs 有磨损均衡） */
    {
        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        if ((uint32_t)(now_ms - s_yaw_save_ms) > 5000u) {
            s_yaw_save_ms = now_ms;
            yaw_save_file(s_snap.yaw);
        }
    }
}

/* letu.gyro_init([flip=False, dlpf=0]) -> 0 成功 / -1 whoami 不对 / -2 i2c 不通
 * flip=False 正装（yaw=-raw），flip=True 倒置（yaw=+raw）。
 * 等价于原库 mpu.begin() + mpu.calcGyroOffsets()（500 次 ×1ms）。
 * 必须先把机器静止放好，和原 Arduino 流程一样。 */
static mp_obj_t letu_gyro_init(size_t n_args, const mp_obj_t *args)
{
    bool invert = (n_args > 0) ? mp_obj_get_int(args[0]) != 0 : false;
    int dlpf = (n_args > 1) ? (int)mp_obj_get_int(args[1]) : 0;

    s_gz_inv = invert;
    s_gyro_ok = false;
    s_gyro_err = 0;

    uint8_t who = 0;
    if (!mpu_burst(MPU_REG_WHOAMI, &who, 1)) {
        s_gyro_err = s_last_i2c_err;       /* 真实 esp_err：259=驱动没装，其他=器件无响应 */
        return mp_obj_new_int(-2);
    }
    s_gyro_who = who;
    if ((who & 0x7E) != 0x68) { s_gyro_err = -1; return mp_obj_new_int(-1); }

    if (!mpu_write_reg(MPU_REG_PWR, 0x01)) {
        s_gyro_err = s_last_i2c_err;
        return mp_obj_new_int(-2);
    }
    vTaskDelay(pdMS_TO_TICKS(50));
    mpu_write_reg(MPU_REG_SMPLRT, 0x00);
    mpu_write_reg(MPU_REG_CONFIG, (uint8_t)(dlpf & 0x07));
    mpu_write_reg(MPU_REG_GYROCFG, 0x00);    /* ±250 dps */
    mpu_write_reg(MPU_REG_ACCCFG, 0x00);     /* ±2 g */

    /* 零偏标定：500 次 × 1ms，和 MPU6050_light::calcGyroOffsets 完全一致 */
    float sx = 0, sy = 0, sz = 0;
    int ok = 0;
    for (int i = 0; i < 500; i++) {
        int16_t r[7];
        if (mpu_fetch(r)) {
            sx += (float)r[4] / 131.0f;
            sy += (float)r[5] / 131.0f;
            sz += (float)r[6] / 131.0f;
            ok++;
        }
        vTaskDelay(1);
    }
    if (ok < 100) { s_gyro_err = -3; return mp_obj_new_int(-3); }

    s_gbias[0] = sx / (float)ok;
    s_gbias[1] = sy / (float)ok;
    s_gbias[2] = sz / (float)ok;
    s_yaw_raw = 0.0f;
    s_still_ms = 0;
    s_mpu_last_us = esp_timer_get_time();
    s_gyro_ok = true;

    {
        portENTER_CRITICAL(&s_snap_mux);
        s_snap.yaw = 0.0f;
        s_snap.gyro_ok = 1;
        portEXIT_CRITICAL(&s_snap_mux);
    }
    return mp_obj_new_int(0);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_gyro_init_obj, 0, 2, letu_gyro_init);

static mp_obj_t letu_yaw(void)
{
    letu_snap_t s;
    portENTER_CRITICAL(&s_snap_mux);
    s = s_snap;
    portEXIT_CRITICAL(&s_snap_mux);
    return mp_obj_new_float((mp_float_t)s.yaw);
}
static MP_DEFINE_CONST_FUN_OBJ_0(letu_yaw_obj, letu_yaw);

static mp_obj_t letu_yaw_reset(size_t n_args, const mp_obj_t *args)
{
    float v = (n_args > 0) ? (float)mp_obj_get_float(args[0]) : 0.0f;
    s_yaw_raw = s_gz_inv ? v : -v;
    portENTER_CRITICAL(&s_snap_mux);
    s_snap.yaw = v;
    portEXIT_CRITICAL(&s_snap_mux);
    yaw_save_file(v);              /* 归零马上落 flash，断电也不会回到旧角度 */
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_yaw_reset_obj, 0, 1, letu_yaw_reset);

static mp_obj_t letu_gyro_z(void)
{
    letu_snap_t s;
    portENTER_CRITICAL(&s_snap_mux);
    s = s_snap;
    portEXIT_CRITICAL(&s_snap_mux);
    return mp_obj_new_float((mp_float_t)s.gz);
}
static MP_DEFINE_CONST_FUN_OBJ_0(letu_gyro_z_obj, letu_gyro_z);

static mp_obj_t letu_gyro_xyz(void)
{
    letu_snap_t s;
    portENTER_CRITICAL(&s_snap_mux);
    s = s_snap;
    portEXIT_CRITICAL(&s_snap_mux);
    mp_obj_t r[3] = {
        mp_obj_new_float((mp_float_t)s.gx),
        mp_obj_new_float((mp_float_t)s.gy),
        mp_obj_new_float((mp_float_t)s.gz),
    };
    return mp_obj_new_tuple(3, r);
}
static MP_DEFINE_CONST_FUN_OBJ_0(letu_gyro_xyz_obj, letu_gyro_xyz);

static mp_obj_t letu_acc(void)
{
    letu_snap_t s;
    portENTER_CRITICAL(&s_snap_mux);
    s = s_snap;
    portEXIT_CRITICAL(&s_snap_mux);
    mp_obj_t r[3] = {
        mp_obj_new_float((mp_float_t)s.ax),
        mp_obj_new_float((mp_float_t)s.ay),
        mp_obj_new_float((mp_float_t)s.az),
    };
    return mp_obj_new_tuple(3, r);
}
static MP_DEFINE_CONST_FUN_OBJ_0(letu_acc_obj, letu_acc);

static mp_obj_t letu_temp(void)
{
    letu_snap_t s;
    portENTER_CRITICAL(&s_snap_mux);
    s = s_snap;
    portEXIT_CRITICAL(&s_snap_mux);
    return mp_obj_new_float((mp_float_t)s.temp);
}
static MP_DEFINE_CONST_FUN_OBJ_0(letu_temp_obj, letu_temp);

static mp_obj_t letu_gyro_invert(mp_obj_t b)
{
    s_gz_inv = mp_obj_is_true(b);
    /* 方向也落 flash（'1' = 倒置 / '0' = 正装），屏幕和米思齐下次都读这一份 */
    FILE *f = fopen("/gyro_flip.txt", "w");
    if (f != NULL) {
        fputc(s_gz_inv ? '1' : '0', f);
        fclose(f);
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(letu_gyro_invert_obj, letu_gyro_invert);

static mp_obj_t letu_auto_bias(mp_obj_t b)
{
    s_auto_bias = mp_obj_is_true(b);
    if (!s_auto_bias) s_still_ms = 0;
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(letu_auto_bias_obj, letu_auto_bias);

static mp_obj_t letu_gyro_dlpf(mp_obj_t cfg_in)
{
    int cfg = (int)mp_obj_get_int(cfg_in);
    if (cfg < 0) cfg = 0;
    if (cfg > 6) cfg = 6;
    return mp_obj_new_int(mpu_write_reg(MPU_REG_CONFIG, (uint8_t)cfg) ? 0 : -2);
}
static MP_DEFINE_CONST_FUN_OBJ_1(letu_gyro_dlpf_obj, letu_gyro_dlpf);

/* letu.gyro_bias() -> (bx, by, bz) deg/s，当前零偏 */
static mp_obj_t letu_gyro_bias(void)
{
    mp_obj_t r[3] = {
        mp_obj_new_float((mp_float_t)s_gbias[0]),
        mp_obj_new_float((mp_float_t)s_gbias[1]),
        mp_obj_new_float((mp_float_t)s_gbias[2]),
    };
    return mp_obj_new_tuple(3, r);
}
static MP_DEFINE_CONST_FUN_OBJ_0(letu_gyro_bias_obj, letu_gyro_bias);

/* letu.gyro_bias_update()：手动在当前静止状态重测零偏（约 500ms，阻塞） */
static mp_obj_t letu_gyro_bias_update(void)
{
    float sx = 0, sy = 0, sz = 0;
    int ok = 0;
    for (int i = 0; i < 500; i++) {
        int16_t r[7];
        if (mpu_fetch(r)) {
            sx += (float)r[4] / 131.0f;
            sy += (float)r[5] / 131.0f;
            sz += (float)r[6] / 131.0f;
            ok++;
        }
        vTaskDelay(1);
    }
    if (ok < 100) return mp_obj_new_int(-3);
    s_gbias[0] = sx / (float)ok;
    s_gbias[1] = sy / (float)ok;
    s_gbias[2] = sz / (float)ok;
    return mp_obj_new_int(0);
}
static MP_DEFINE_CONST_FUN_OBJ_0(letu_gyro_bias_update_obj, letu_gyro_bias_update);

/* ================= core0 采样任务 ================= */
static int16_t light_median(int idx)
{
    int16_t t[LIGHT_HIST];
    for (int i = 0; i < LIGHT_HIST; i++) t[i] = s_l_hist[idx][i];
    for (int i = 0; i < LIGHT_HIST - 1; i++)
        for (int j = 0; j < LIGHT_HIST - 1 - i; j++)
            if (t[j] > t[j + 1]) { int16_t x = t[j]; t[j] = t[j + 1]; t[j + 1] = x; }
    return t[LIGHT_HIST / 2];
}

static void sensor_task_publish(void)
{
    portENTER_CRITICAL(&s_snap_mux);
    for (int i = 0; i < ENC_N; i++) {
        if (s_pcnt_ok) {
            /* 不清零读：算与上次的差值，只有接近 ±32000 才清零，
             * 避免每 5ms 清零时撞掉一个正在到来的脉冲（那会系统性少计）。 */
            int16_t v = 0;
            pcnt_get_counter_value((pcnt_unit_t)i, &v);
            int32_t d = (int32_t)v - s_pcnt_last[i];
            s_pcnt_last[i] = (int32_t)v;
            s_enc_acc[i] += d;
            if (v > PCNT_CLEAR_TH || v < -PCNT_CLEAR_TH) {
                pcnt_counter_clear((pcnt_unit_t)i);
                s_pcnt_last[i] = 0;
            }
        } else {
            s_enc_acc[i] = s_enc[i];
        }
        s_snap.enc[i] = s_enc_acc[i] * s_enc_sign[i];
    }
    for (int i = 0; i < LIGHT_N; i++) {
        /* s_light_filter: 1=7 点中值滤波（默认），0=本拍瞬时值直通 */
        s_snap.light[i] = s_light_filter ? light_median(i) : s_snap.light_raw[i];
    }
    portEXIT_CRITICAL(&s_snap_mux);
}

static void letu_sensor_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(SENSOR_PERIOD_MS) > 0
                              ? pdMS_TO_TICKS(SENSOR_PERIOD_MS) : 1;
    int64_t expect = esp_timer_get_time();
    s_mpu_last_us = expect;

    for (;;) {
        int64_t t0 = esp_timer_get_time();

        /* 8 路光电各采一次，进滑动窗 */
        for (int g = 0; g < 2; g++) {
            for (int i = 0; i < 4; i++) {
                int idx = g * 4 + i;
                int v = adc_raw(g, i);
                if (v < 0) continue;
                if (v > 4095) v = 4095;
                if (!s_l_filled[idx]) {
                    for (int k = 0; k < LIGHT_HIST; k++) s_l_hist[idx][k] = (int16_t)v;
                    s_l_filled[idx] = true;
                    s_l_pos[idx] = 0;
                } else {
                    s_l_pos[idx] = (uint8_t)((s_l_pos[idx] + 1) % LIGHT_HIST);
                    s_l_hist[idx][s_l_pos[idx]] = (int16_t)v;
                }
                s_snap.light_raw[idx] = (int16_t)v;
            }
        }

        if (s_gyro_ok) mpu_step(t0);

        sensor_task_publish();

        int64_t t1 = esp_timer_get_time();
        uint32_t work = (uint32_t)(t1 - t0);
        if (work > s_work_max_us) s_work_max_us = work;
        s_loops++;

        vTaskDelayUntil(&last, period);

        expect += (int64_t)SENSOR_PERIOD_MS * 1000;
        int64_t now = esp_timer_get_time();
        int32_t d = (int32_t)(now - expect);
        if (d < 0) d = -d;
        if (d > s_jitter_max_us) s_jitter_max_us = d;
    }
}

/* 上电/换进程时按菜单存的 /gyro_flip.txt 定 Z 轴方向：
   '1' = 倒置 -> s_gz_inv = true（yaw = +raw），'0' = 正装 -> s_gz_inv = false（yaw = -raw）。
   这样米思齐程序里即使没放“陀螺仪初始化”块，yaw 方向也和屏幕（看Yaw）一致。 */
static void gyro_dir_from_file(void)
{
    FILE *f = fopen("/gyro_flip.txt", "r");
    if (f == NULL) return;
    int c = fgetc(f);
    fclose(f);
    if (c == '1') s_gz_inv = true;      /* 倒置：Z 轴反号，yaw 取 +raw */
    else if (c == '0') s_gz_inv = false; /* 正装：yaw 取 -raw */
}

static void sensor_task_start(void)
{
    if (s_task_started) return;
    s_task_started = true;
    gyro_dir_from_file();      /* 先定 Z 轴方向（倒置参数也在 flash 里） */
    yaw_load_file();           /* 再把上次存的 yaw 恢复回来 */
    adc_init_once();
    xTaskCreatePinnedToCore(letu_sensor_task, "letu_sen", 4096, NULL, 10, NULL, 0);
}

static void enc_init_once(void)
{
    if (s_enc_ready) return;
    s_enc_ready = true;

    if (pcnt_poll_setup()) {
        s_pcnt_ok = true;
        for (int i = 0; i < ENC_N; i++) s_enc_acc[i] = 0;
    } else {
        enc_isr_setup();
    }
    sensor_task_start();
}

/* letu.enc(no) -> 累计计数（1..4） */
static mp_obj_t letu_enc(mp_obj_t no_in)
{
    int no = (int)mp_obj_get_int(no_in);
    if (no < 1 || no > ENC_N) mp_raise_ValueError(MP_ERROR_TEXT("enc 1..4"));
    enc_init_once();
    mp_int_t v;
    portENTER_CRITICAL(&s_snap_mux);
    v = (mp_int_t)s_snap.enc[no - 1];
    portEXIT_CRITICAL(&s_snap_mux);
    return mp_obj_new_int(v);
}
static MP_DEFINE_CONST_FUN_OBJ_1(letu_enc_obj, letu_enc);

/* letu.enc4() -> (m1, m2, m3, m4)，一次读四个，省 3 次调用 */
static mp_obj_t letu_enc4(void)
{
    enc_init_once();
    mp_obj_t r[4];
    portENTER_CRITICAL(&s_snap_mux);
    for (int i = 0; i < 4; i++) r[i] = mp_obj_new_int((mp_int_t)s_snap.enc[i]);
    portEXIT_CRITICAL(&s_snap_mux);
    return mp_obj_new_tuple(4, r);
}
static MP_DEFINE_CONST_FUN_OBJ_0(letu_enc4_obj, letu_enc4);

/* letu.enc_raw(no) -> 未做方向校正 */
static mp_obj_t letu_enc_raw(mp_obj_t no_in)
{
    int no = (int)mp_obj_get_int(no_in);
    if (no < 1 || no > ENC_N) mp_raise_ValueError(MP_ERROR_TEXT("enc 1..4"));
    enc_init_once();
    mp_int_t v;
    portENTER_CRITICAL(&s_snap_mux);
    v = (mp_int_t)s_enc_acc[no - 1];
    portEXIT_CRITICAL(&s_snap_mux);
    return mp_obj_new_int(v);
}
static MP_DEFINE_CONST_FUN_OBJ_1(letu_enc_raw_obj, letu_enc_raw);

static mp_obj_t letu_enc_version(void)
{
    enc_init_once();
    return mp_obj_new_str(s_pcnt_ok ? "pcnt-poll" : "isr", s_pcnt_ok ? 9 : 3);
}
static MP_DEFINE_CONST_FUN_OBJ_0(letu_enc_version_obj, letu_enc_version);

static mp_obj_t letu_enc_reset(size_t n_args, const mp_obj_t *args)
{
    enc_init_once();
    int lo = 0, hi = ENC_N;
    if (n_args > 0) {
        int no = (int)mp_obj_get_int(args[0]);
        if (no < 1 || no > ENC_N) mp_raise_ValueError(MP_ERROR_TEXT("enc 1..4"));
        lo = no - 1;
        hi = no;
    }
    portENTER_CRITICAL(&s_snap_mux);
    for (int i = lo; i < hi; i++) {
        if (s_pcnt_ok) {
            int16_t dummy = 0;
            pcnt_get_counter_value((pcnt_unit_t)i, &dummy);
            pcnt_counter_clear((pcnt_unit_t)i);
            s_pcnt_last[i] = 0;
        }
        s_enc_acc[i] = 0;
        s_enc[i] = 0;
        s_snap.enc[i] = 0;
    }
    portEXIT_CRITICAL(&s_snap_mux);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_enc_reset_obj, 0, 1, letu_enc_reset);

static mp_obj_t letu_enc_sign_set(mp_obj_t no_in, mp_obj_t s_in)
{
    int no = (int)mp_obj_get_int(no_in);
    if (no < 1 || no > ENC_N) mp_raise_ValueError(MP_ERROR_TEXT("enc 1..4"));
    s_enc_sign[no - 1] = mp_obj_get_int(s_in) < 0 ? -1 : 1;
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(letu_enc_sign_obj, letu_enc_sign_set);

/* letu.light(id, [group]) -> 快照里的 5 点中值（原始 0..4095，未归一化） */
static mp_obj_t letu_light(size_t n_args, const mp_obj_t *args)
{
    if (n_args < 1) mp_raise_ValueError(MP_ERROR_TEXT("light(id, group=0)"));
    int id = (int)mp_obj_get_int(args[0]);
    int group = (n_args > 1) ? (int)mp_obj_get_int(args[1]) : 0;
    if (id < 0 || id > 3) mp_raise_ValueError(MP_ERROR_TEXT("id 0..3"));
    enc_init_once();
    int idx = (group ? 4 : 0) + id;
    mp_int_t v;
    portENTER_CRITICAL(&s_snap_mux);
    v = (mp_int_t)s_snap.light[idx];
    portEXIT_CRITICAL(&s_snap_mux);
    return mp_obj_new_int(v);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_light_obj, 1, 2, letu_light);

/* letu.light4([group]) -> (v0, v1, v2, v3) */
static mp_obj_t letu_light4(size_t n_args, const mp_obj_t *args)
{
    int group = (n_args > 0) ? (int)mp_obj_get_int(args[0]) : 0;
    enc_init_once();
    int base = group ? 4 : 0;
    mp_obj_t r[4];
    portENTER_CRITICAL(&s_snap_mux);
    for (int i = 0; i < 4; i++) r[i] = mp_obj_new_int((mp_int_t)s_snap.light[base + i]);
    portEXIT_CRITICAL(&s_snap_mux);
    return mp_obj_new_tuple(4, r);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_light4_obj, 0, 1, letu_light4);

/* letu.light_raw(id, [group]) -> 本拍瞬时值（0..4095）
 * 不走 5 点中值，延迟只有 0~SENSOR_PERIOD_MS（平均 2.5ms）；
 * 给巡线这类要低延迟的场合用，抖动比 light() 大。 */
static mp_obj_t letu_light_raw(size_t n_args, const mp_obj_t *args)
{
    if (n_args < 1) mp_raise_ValueError(MP_ERROR_TEXT("light_raw(id, group=0)"));
    int id = (int)mp_obj_get_int(args[0]);
    int group = (n_args > 1) ? (int)mp_obj_get_int(args[1]) : 0;
    if (id < 0 || id > 3) mp_raise_ValueError(MP_ERROR_TEXT("id 0..3"));
    enc_init_once();
    int idx = (group ? 4 : 0) + id;
    mp_int_t v;
    portENTER_CRITICAL(&s_snap_mux);
    v = (mp_int_t)s_snap.light_raw[idx];
    portEXIT_CRITICAL(&s_snap_mux);
    return mp_obj_new_int(v);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_light_raw_obj, 1, 2, letu_light_raw);

/* letu.light_filter([mode]) -> 当前模式
 *   mode = 1：7 点中值滤波（默认，抗噪，延迟约 5+15ms）
 *   mode = 0：本拍瞬时值，无滤波（延迟 0~5ms，抖）
 * 不传参数只查询。切换时清空滑动窗，避免新旧数据混着算中值。 */
static mp_obj_t letu_light_filter(size_t n_args, const mp_obj_t *args)
{
    if (n_args > 0) {
        int m = mp_obj_get_int(args[0]) ? 1 : 0;
        if (m != s_light_filter) {
            s_light_filter = m;
            for (int i = 0; i < LIGHT_N; i++) s_l_filled[i] = false;
        }
    }
    return mp_obj_new_int(s_light_filter);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_light_filter_obj, 0, 1, letu_light_filter);

/* ================= 光电校准表 + C 端巡线 =================
 * 目标：所有巡线/编码/陀螺仪的阻塞控制循环都放在 C 里跑，
 * Python 只下发一次参数、调一次函数，中间不再逐轮过解释器。
 *
 * 校准值由 Python 在 _load() 后逐个下发（light_calib），
 * 光值映射公式与 motorrun._value 完全一致：
 *     v = (raw - lo) * 100 / span，钳到 0..100
 */
static int s_cal[2][4][2] = {
    {{0, 4095}, {0, 4095}, {0, 4095}, {0, 4095}},
    {{0, 4095}, {0, 4095}, {0, 4095}, {0, 4095}},
};
static int s_line_mode = 0;      /* 0 = 黑线（值小算压线），1 = 白线 */

#define C_LIM(v, lo, hi) ((v) < (lo) ? (lo) : ((v) > (hi) ? (hi) : (v)))

static int light_value(int group, int id)
{
    if (id < 0 || id > 3) return 0;
    int g = group ? 1 : 0;
    int lo = s_cal[g][id][0];
    int hi = s_cal[g][id][1];
    int span = hi - lo;
    if (span <= 0) return 0;
    int idx = (g ? 4 : 0) + id;
    int16_t raw;
    portENTER_CRITICAL(&s_snap_mux);
    raw = s_snap.light[idx];
    portEXIT_CRITICAL(&s_snap_mux);
    if (raw < 0) return -1;
    int v = ((int)raw - lo) * 100 / span;
    if (v < 0) v = 0;
    else if (v > 100) v = 100;
    return v;
}

/* letu.light_calib(group, id, lo, hi) */
static mp_obj_t letu_light_calib(size_t n_args, const mp_obj_t *args)
{
    if (n_args < 4) mp_raise_ValueError(MP_ERROR_TEXT("light_calib(group,id,lo,hi)"));
    int g = mp_obj_get_int(args[0]) ? 1 : 0;
    int id = (int)mp_obj_get_int(args[1]);
    if (id < 0 || id > 3) mp_raise_ValueError(MP_ERROR_TEXT("id 0..3"));
    s_cal[g][id][0] = (int)mp_obj_get_int(args[2]);
    s_cal[g][id][1] = (int)mp_obj_get_int(args[3]);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_light_calib_obj, 4, 4, letu_light_calib);

static void c_run12(int l, int r);

/* ---- 巡线专用：现采 A 组 4 路 ADC（不走 core0 快照） ----
 * core0 快照受 FreeRTOS tick(10ms) 限制，滞后 10~30ms；
 * 巡线在 C 循环里自己采，延迟 <0.2ms，等价于 Arduino 的现采现用。
 * s_light_filter=1 时叠 3 点中值（额外 ~2ms），=0 时纯瞬时值。
 */
static int16_t s_lf_hist[4][3];
static uint8_t s_lf_pos[4];
static bool    s_lf_fill[4];

static void lf_reset(void)
{
    for (int i = 0; i < 4; i++) s_lf_fill[i] = false;
}

static int lf_raw(int id)
{
    int raw = adc_raw(0, id);
    if (raw < 0) return -1;
    if (raw > 4095) raw = 4095;
    if (!s_light_filter) return raw;
    if (!s_lf_fill[id]) {
        for (int k = 0; k < 3; k++) s_lf_hist[id][k] = (int16_t)raw;
        s_lf_fill[id] = true;
        s_lf_pos[id] = 0;
    } else {
        s_lf_pos[id] = (uint8_t)((s_lf_pos[id] + 1) % 3);
        s_lf_hist[id][s_lf_pos[id]] = (int16_t)raw;
    }
    int a = s_lf_hist[id][0], b = s_lf_hist[id][1], c = s_lf_hist[id][2];
    int mx = (a > b) ? ((a > c) ? a : c) : ((b > c) ? b : c);
    int mn = (a < b) ? ((a < c) ? a : c) : ((b < c) ? b : c);
    return a + b + c - mn - mx;
}

/* 0..100，A 组，映射公式与 motorrun._value 一致 */
static int lf_val(int id)
{
    int raw = lf_raw(id);
    if (raw < 0) return -1;
    int lo = s_cal[0][id][0], hi = s_cal[0][id][1];
    int span = hi - lo;
    if (span <= 0) return 0;
    int v = (raw - lo) * 100 / span;
    if (v < 0) v = 0;
    else if (v > 100) v = 100;
    return v;
}

/* ---- 长循环里的中断点：每 64 轮（约 64ms）查一次长按 BOOT / Ctrl-C ---- */
static uint32_t s_abort_cnt;
static void c_abort_tick(void)
{
    if ((++s_abort_cnt & 0x3F) != 0) return;
    /* 有 pending 的 KeyboardInterrupt 时这里会直接 longjmp 抛出；
     * 电机已在 abort_monitor 里先停掉（长按 BOOT 600ms）。 */
    mp_handle_pending(true);
}


/* letu.line_mode([mode]) 查询/设置黑线(0)白线(1) */
static mp_obj_t letu_line_mode_fn(size_t n_args, const mp_obj_t *args)
{
    if (n_args > 0) s_line_mode = mp_obj_get_int(args[0]) ? 1 : 0;
    return mp_obj_new_int(s_line_mode);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_line_mode_obj, 0, 1, letu_line_mode_fn);

/* (左, 右) 逻辑速度 → 四路电机，四路一律同号。
 * 这台车 M2/M4 的方向位是反向（motorrun 默认 1,0,1,0），物理上四轮同向；
 * 所以 l==r 是直行、l==-r 是原地自转。只驱动 M1/M2 会让麦轮两轮打滑，车看着不动。 */
static void c_run12(int l, int r)
{
    motor_apply(1, l);
    motor_apply(2, r);
    if (s_four_wheel) {
        motor_apply(3, l);
        motor_apply(4, r);
    }
}

/* 闭环直出：不带死区抬升，用于陀螺仪转角/公转这类“PWM 就是控制量”的场合 */
static void c_run12_raw(int l, int r)
{
    motor_apply_ex(1, l, 0);
    motor_apply_ex(2, r, 0);
    if (s_four_wheel) {
        motor_apply_ex(3, l, 0);
        motor_apply_ex(4, r, 0);
    }
}

static int c_on_line(int v, int yuzhi)
{
    return s_line_mode ? (v > yuzhi) : (v < yuzhi);
}

static int64_t c_enc_get(int i)
{
    /* C 闭环不再经过 Python 的 letu.enc()，这里保证 PCNT 已经装好；
     * 否则 s_snap.enc 恒为 0，闭环会以为“一点没动”，车要么不动要么一直推。 */
    enc_init_once();
    int64_t v;
    portENTER_CRITICAL(&s_snap_mux);
    v = s_snap.enc[i];
    portEXIT_CRITICAL(&s_snap_mux);
    return v;
}
/* 闭环用原始计数（不乘 s_enc_sign），与 Arduino 原版 getenc_count() 完全一致：
 * 自转时两轮一正一负，原始值相加才会互相抵消，同步 PID 的 corr≈0；
 * 乘了方向符号后两轮同号，e=c1+c2 变成 2×行程，corr 一直顶着差速，
 * 两轮越转越不同步，转角就永远判不到位。屏幕/Python 的 letu.enc 仍走带符号的 c_enc_get。 */
static int64_t c_enc_raw(int i)
{
    enc_init_once();
    int64_t v;
    portENTER_CRITICAL(&s_snap_mux);
    v = s_enc_acc[i];
    portEXIT_CRITICAL(&s_snap_mux);
    return v;
}

/* 编码直线：与 LetuEncoder.driveStraight 同算法（余弦加减速 + 轮速同步 + 差速限幅）
 * 返回走完的编码数 */
static int c_drive_straight(int forward, int minSpeed, int maxSpeed,
                            float syncKp, float syncKi, float syncKd,
                            float distance, float wheelD, float encPerRot)
{
    const float PI_F = 3.1415926f;
    if (encPerRot <= 0 || wheelD <= 0) return 0;
    float cmPerEnc = (wheelD * PI_F) / encPerRot;
    int target = (int)((distance < 0 ? -distance : distance) / cmPerEnc);
    if (target <= 0) {
        c_run12(0, 0);
        return 0;
    }

    const int MAX_SPEED_LIMIT = 100;
    const float KP_START = 0.5f, KP_RUN = 1.0f, KP_STOP = 0.6f;
    const float I_LIMIT = 20.0f, DEAD_BAND = 2.0f;

    int64_t c1_0 = c_enc_raw(0);
    int64_t c2_0 = c_enc_raw(1);
    float syncI = 0.0f, syncLast = 0.0f;
    float maxSpeedActual = (float)C_LIM(maxSpeed, minSpeed, MAX_SPEED_LIMIT);
    float accEnc = target * 0.2f;
    float decEnc = target * 0.3f;

    int64_t last = esp_timer_get_time();
    while (1) {
        int64_t now = esp_timer_get_time();
        if (now - last < 5000) { esp_rom_delay_us(200); c_abort_tick(); continue; }
        float dt = (float)(now - last) / 1000000.0f;
        if (dt <= 0.0f) dt = 0.005f;
        last = now;

        int64_t c1 = c_enc_raw(0) - c1_0;
        int64_t c2 = c_enc_raw(1) - c2_0;
        float traveled = ((float)c1 + (float)c2) / 2.0f;
        float absTraveled = traveled < 0 ? -traveled : traveled;

        if (absTraveled >= (float)target) break;

        float remain = (float)target - absTraveled;
        float cs;
        if (absTraveled < accEnc) {
            float t = absTraveled / accEnc;
            cs = (float)minSpeed + (maxSpeedActual - (float)minSpeed) * ((1.0f - cosf(t * PI_F)) / 2.0f);
        } else if (absTraveled > (float)target - decEnc) {
            float t = remain / decEnc;
            cs = (float)minSpeed + (maxSpeedActual - (float)minSpeed) * ((1.0f - cosf(t * PI_F)) / 2.0f);
        } else {
            cs = maxSpeedActual;
        }
        cs = (float)C_LIM((int)(cs + 0.5f), minSpeed, MAX_SPEED_LIMIT);

        float kp;
        if (absTraveled < accEnc) kp = syncKp * KP_START;
        else if (absTraveled > (float)target - decEnc) kp = syncKp * KP_STOP;
        else kp = syncKp * KP_RUN;

        float err = (float)(c1 - c2);
        float D = (err - syncLast) / dt;
        float raw = kp * err + syncKi * syncI + syncKd * D;
        if ((raw < 30.0f && raw > -30.0f) && (err > DEAD_BAND || err < -DEAD_BAND)) {
            syncI += err;
            syncI = C_LIM(syncI, -I_LIMIT, I_LIMIT);
        }
        float corrLim = cs * 0.45f;
        if (corrLim < 4.0f) corrLim = 4.0f;
        float corr = C_LIM(raw, -corrLim, corrLim);
        syncLast = err;

        float L, R;
        if (forward) {
            float floor = minSpeed * 0.4f;
            L = C_LIM(cs - corr, floor, (float)MAX_SPEED_LIMIT);
            R = C_LIM(cs + corr, floor, (float)MAX_SPEED_LIMIT);
        } else {
            float ceil = -minSpeed * 0.4f;
            L = C_LIM(-cs - corr, (float)-MAX_SPEED_LIMIT, ceil);
            R = C_LIM(-cs + corr, (float)-MAX_SPEED_LIMIT, ceil);
        }
        c_run12((int)L, (int)R);
    }
    c_run12(0, 0);
    return target;
}

/* letu.line_four_junction(junctionSign, count, spdMin, spdMax, kp, ki, kd,
 *                         yuzhi, distance, [wheelD=5.6, encPerRot=1040])
 * 四路光电巡线 + 数路口，完整循环在 C 里。 */
static mp_obj_t letu_line_four_junction(size_t n_args, const mp_obj_t *args)
{
    if (n_args < 9) mp_raise_ValueError(MP_ERROR_TEXT("need 9 args"));
    lf_reset();
    c_abort_tick();
    int sign = (int)mp_obj_get_int(args[0]);
    int target = (int)mp_obj_get_int(args[1]);
    int spdMin = (int)mp_obj_get_int(args[2]);
    int spdMax = (int)mp_obj_get_int(args[3]);
    float kp = (float)mp_obj_get_float(args[4]);
    float ki = (float)mp_obj_get_float(args[5]);
    float kd = (float)mp_obj_get_float(args[6]);
    int yuzhi = (int)mp_obj_get_int(args[7]);
    float distance = (float)mp_obj_get_float(args[8]);
    float wheelD = (n_args > 9) ? (float)mp_obj_get_float(args[9]) : 5.6f;
    float encPR = (n_args > 10) ? (float)mp_obj_get_float(args[10]) : 1040.0f;

    float error = 0, I = 0, errorLast = 0;
    int idx = 0;
    int junctionCounter = 0;
    int inJunction = 0;
    int64_t lastJunction = 0;

    int64_t t0 = esp_timer_get_time();
    while (junctionCounter < target) {
        int jl = lf_val(3);
        int jr = lf_val(0);
        int lv = lf_val(2);
        int rv = lf_val(1);

        error = (s_line_mode == 0) ? (float)(lv - rv) : (float)(rv - lv);
        I += error;
        I = C_LIM(I, -5.0f, 5.0f);
        float D = error - errorLast;
        float DIR = kp * error + ki * I + kd * D;
        errorLast = error;

        if (spdMax > spdMin && idx < spdMax - spdMin) idx++;
        float addSpeed = (float)(spdMin + idx);
        c_run12((int)(addSpeed + DIR), (int)(addSpeed - DIR));

        int hit = 0;
        if (sign == 1) hit = c_on_line(jr, yuzhi);
        else if (sign == 4) hit = c_on_line(jl, yuzhi);
        else if (sign == 14) hit = c_on_line(jl, yuzhi) && c_on_line(jr, yuzhi);
        else if (sign == 104) hit = c_on_line(jl, yuzhi) || c_on_line(jr, yuzhi);

        int64_t now = esp_timer_get_time();
        if (hit) {
            if (!inJunction && (now - lastJunction) > 50000) {
                inJunction = 1;
                junctionCounter++;
                lastJunction = now;
            }
        } else {
            inJunction = 0;
        }
        esp_rom_delay_us(1000);   /* 1ms 一轮，等效 1kHz 采样 */
    }

    c_run12(0, 0);

    if (distance > 0.0f) {
        c_drive_straight(1, 20, 20, 0.5f, 0.006f, 0.01f, distance, wheelD, encPR);
    }
    c_run12(0, 0);
    esp_rom_delay_us(25000);
    (void)t0;
    return mp_obj_new_int(junctionCounter);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_line_four_junction_obj, 9, 11, letu_line_four_junction);

/* ================= 第二批：follower 全部循环下沉 C =================
 * 原则：凡是 while/for 控制循环，都搬进 C；Python 侧只留一行调用。
 */
static mp_obj_t letu_beep(size_t n_args, const mp_obj_t *args);
static void letu_beep_ms(int ms, int times)
{
    mp_obj_t a[2] = { mp_obj_new_int(ms), mp_obj_new_int(times) };
    letu_beep(2, a);
}

static void c_wait_ms(int ms)
{
    if (ms >= 20) vTaskDelay(pdMS_TO_TICKS(ms));
    else if (ms > 0) esp_rom_delay_us((uint32_t)ms * 1000);
}

/* I 归一化：_map(I,-1000,1000,-5,5) => I/200 */
#define C_I_NORM(i) ((i) / 200.0f)

/* ---------- 对齐 ---------- */
static mp_obj_t letu_align_to_line(size_t n, const mp_obj_t *a)
{
    lf_reset();
    c_abort_tick();
    int goBack = mp_obj_get_int(a[0]);
    float kp = (float)mp_obj_get_float(a[1]);
    float kd = (float)mp_obj_get_float(a[2]);
    int thrAlign = (int)mp_obj_get_int(a[3]);
    float lastL = 0, lastR = 0;
    int d = goBack ? 1 : -1;
    int thr = 50, stableNeed = 5, stableCnt = 0;
    int64_t t0 = esp_timer_get_time();
    while ((esp_timer_get_time() - t0) < 1500000) {
        int L = lf_val(3), R = lf_val(0);
        float errL, errR;
        if (s_line_mode == 0) { errL = (float)(L - thr); errR = (float)(R - thr); }
        else { errL = (float)(thr - L); errR = (float)(thr - R); }
        float ls = (errL * kp + (errL - lastL) * kd) * d;
        float rs = (errR * kp + (errR - lastR) * kd) * d;
        c_run12((int)C_LIM(ls, -60.0f, 60.0f), (int)C_LIM(rs, -60.0f, 60.0f));
        lastL = errL; lastR = errR;
        esp_rom_delay_us(1000);
        float aL = errL < 0 ? -errL : errL;
        float aR = errR < 0 ? -errR : errR;
        if (aL < (float)thrAlign && aR < (float)thrAlign) {
            if (++stableCnt >= stableNeed) break;
        } else stableCnt = 0;
    }
    c_run12(0, 0);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_align_to_line_obj, 4, 4, letu_align_to_line);

static mp_obj_t letu_align_vertical_line(size_t n, const mp_obj_t *a)
{
    lf_reset();
    c_abort_tick();
    float kp = (float)mp_obj_get_float(a[0]);
    float kd = (float)mp_obj_get_float(a[1]);
    int thrAlign = (int)mp_obj_get_int(a[2]);
    float lastTurn = 0;
    int thr = 50, stableNeed = 2, minTurn = 10, stableCnt = 0;
    int64_t t0 = esp_timer_get_time();
    while ((esp_timer_get_time() - t0) < 1000000) {
        int L = lf_val(2), R = lf_val(1);
        float errL, errR;
        if (s_line_mode == 0) { errL = (float)(L - thr); errR = (float)(R - thr); }
        else { errL = (float)(thr - L); errR = (float)(thr - R); }
        float turnErr = errL - errR;
        float ts = turnErr * kp + (turnErr - lastTurn) * kd;
        if (ts > 0 && ts < minTurn) ts = minTurn;
        else if (ts < 0 && ts > -minTurn) ts = -minTurn;
        ts = C_LIM(ts, -60.0f, 60.0f);
        c_run12((int)ts, -(int)ts);
        lastTurn = turnErr;
        esp_rom_delay_us(1000);
        int aligned;
        if (s_line_mode == 0) aligned = (errL > thrAlign) && (errR > thrAlign);
        else aligned = (errL < thrAlign) && (errR < thrAlign);
        if (aligned) { if (++stableCnt >= stableNeed) break; }
        else stableCnt = 0;
    }
    c_run12(0, 0);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_align_vertical_line_obj, 3, 3, letu_align_vertical_line);

/* ---------- 转向 ---------- */
static mp_obj_t letu_turn_stop_at_line(size_t n, const mp_obj_t *a)
{
    lf_reset();
    c_abort_tick();
    int dir = mp_obj_get_int(a[0]);
    int id = (int)mp_obj_get_int(a[1]);
    int speed = (int)mp_obj_get_int(a[2]);
    int thr = (int)mp_obj_get_int(a[3]);
    int pass = mp_obj_get_int(a[4]);
    int l = (dir == 1) ? -speed : speed;
    int r = (dir == 1) ? speed : -speed;
    int guard = 0;
    while (c_on_line(light_value(0, id), thr) && guard < 20000) { c_run12(l, r); esp_rom_delay_us(500); guard++; }
    guard = 0;
    while (!c_on_line(light_value(0, id), thr) && guard < 20000) { c_run12(l, r); esp_rom_delay_us(500); guard++; }
    if (pass) {
        guard = 0;
        while (c_on_line(light_value(0, id), thr) && guard < 20000) { c_run12(l, r); esp_rom_delay_us(500); guard++; }
    }
    c_run12(0, 0);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_turn_stop_at_line_obj, 5, 5, letu_turn_stop_at_line);

static mp_obj_t letu_turn_in_place(size_t n, const mp_obj_t *a)
{
    lf_reset();
    c_abort_tick();
    int left = mp_obj_get_int(a[0]);
    int speed = (int)mp_obj_get_int(a[1]);
    float kp = (float)mp_obj_get_float(a[2]);
    int yuzhi = (int)mp_obj_get_int(a[3]);
    int count = (int)mp_obj_get_int(a[4]);
    int beep = mp_obj_get_int(a[5]);
    float kd = 0.2f;
    int sl = left ? -speed : speed;
    int sr = left ? speed : -speed;
    for (int k = 0; k < count; k++) {
        c_run12(sl, sr);
        c_wait_ms(100);
        int guard = 0;
        while (guard++ < 50000) {
            int s3 = lf_val(3), s0 = lf_val(0);
            int s2 = lf_val(2), s1 = lf_val(1);
            if ((left && c_on_line(s3, yuzhi)) || ((!left) && c_on_line(s0, yuzhi))) {
                if (left) c_run12(-15, 15); else c_run12(15, -15);
                esp_rom_delay_us(200);
                continue;
            }
            if ((left && c_on_line(s2, yuzhi)) || ((!left) && c_on_line(s1, yuzhi))) {
                c_run12(0, 0);
                break;
            }
            esp_rom_delay_us(200);
        }
        float lasterr = 0;
        int64_t t0 = esp_timer_get_time();
        while ((esp_timer_get_time() - t0) < 100000) {
            int s2 = lf_val(2), s1 = lf_val(1);
            float err = left ? (float)(s2 - s1) : (float)(s1 - s2);
            float pwm = kp * err + kd * (err - lasterr);
            if (left) c_run12((int)pwm, -(int)pwm);
            else c_run12(-(int)pwm, (int)pwm);
            lasterr = err;
            esp_rom_delay_us(1000);
        }
        c_run12(0, 0);
    }
    if (count > 0 && beep) letu_beep_ms(50, 1);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_turn_in_place_obj, 6, 6, letu_turn_in_place);

static mp_obj_t letu_rotate_by_seeline(size_t n, const mp_obj_t *a)
{
    lf_reset();
    c_abort_tick();
    int ls = (int)mp_obj_get_int(a[0]);
    int rs = (int)mp_obj_get_int(a[1]);
    int id = (int)mp_obj_get_int(a[2]);
    int yuzhi = (int)mp_obj_get_int(a[3]);
    int delayed = (int)mp_obj_get_int(a[4]);
    int guard = 0;
    while (!c_on_line(light_value(0, id), yuzhi) && guard++ < 50000) {
        c_run12(ls, rs);
        esp_rom_delay_us(500);
    }
    if (delayed > 0) {
        c_run12(30, 30);
        c_wait_ms(delayed);
    }
    c_run12(0, 0);
    letu_beep_ms(50, 1);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_rotate_by_seeline_obj, 5, 5, letu_rotate_by_seeline);

/* ---------- 单光巡线 ---------- */
static mp_obj_t letu_line_one_yuzhi(size_t n, const mp_obj_t *a)
{
    lf_reset();
    c_abort_tick();
    int direction = mp_obj_get_int(a[0]);
    int spdMin = (int)mp_obj_get_int(a[1]);
    int spdMax = (int)mp_obj_get_int(a[2]);
    float kp = (float)mp_obj_get_float(a[3]);
    float ki = (float)mp_obj_get_float(a[4]);
    float kd = (float)mp_obj_get_float(a[5]);
    int id = (int)mp_obj_get_int(a[6]);
    int yuzhi = (int)mp_obj_get_int(a[7]);
    float error = 0, errorLast = 0, I = 0;
    int idx = 0, lightYuzhi = 50;
    int guard = 0;
    while (!c_on_line(light_value(0, id), yuzhi) && guard++ < 100000) {
        int v = light_value(0, id);
        if (s_line_mode == 0) error = direction ? (float)(lightYuzhi - v) : (float)(v - lightYuzhi);
        else error = direction ? (float)(v - lightYuzhi) : (float)(lightYuzhi - v);
        I += error;
        I = C_LIM(I, -1000.0f, 1000.0f);
        float In = C_I_NORM(I);
        float D = error - errorLast;
        float DIR = kp * error + (ki * In + kd * D);
        errorLast = error;
        float addSpeed;
        if (spdMax > spdMin) { if (idx < spdMax - spdMin) idx++; addSpeed = (float)(spdMin + idx); }
        else addSpeed = (float)spdMin;
        c_run12((int)(addSpeed + DIR), (int)(addSpeed - DIR));
        esp_rom_delay_us(2000);
    }
    c_run12(0, 0);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_line_one_yuzhi_obj, 8, 8, letu_line_one_yuzhi);

static mp_obj_t letu_line_one_time(size_t n, const mp_obj_t *a)
{
    lf_reset();
    c_abort_tick();
    int direction = mp_obj_get_int(a[0]);
    int spdMin = (int)mp_obj_get_int(a[1]);
    int spdMax = (int)mp_obj_get_int(a[2]);
    float kp = (float)mp_obj_get_float(a[3]);
    float ki = (float)mp_obj_get_float(a[4]);
    float kd = (float)mp_obj_get_float(a[5]);
    int id = (int)mp_obj_get_int(a[6]);
    int delayed = (int)mp_obj_get_int(a[7]);
    float error = 0, errorLast = 0, I = 0;
    int idx = 0, lightYuzhi = 50;
    int64_t t0 = esp_timer_get_time();
    while ((esp_timer_get_time() - t0) < (int64_t)delayed * 1000) {
        int v = light_value(0, id);
        if (s_line_mode == 0) error = (float)(lightYuzhi - v);
        else error = (float)(v - lightYuzhi);
        if (!direction) error = -error;
        I += error;
        I = C_LIM(I, -1000.0f, 1000.0f);
        float In = C_I_NORM(I);
        float D = error - errorLast;
        float DIR = kp * error + ki * In + kd * D;
        errorLast = error;
        if (spdMax > spdMin && idx < spdMax - spdMin) idx++;
        float addSpeed = (float)(spdMin + idx);
        c_run12((int)(addSpeed + DIR), (int)(addSpeed - DIR));
        esp_rom_delay_us(2000);
    }
    c_run12(0, 0);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_line_one_time_obj, 8, 8, letu_line_one_time);

/* ---------- 双光巡线 ---------- */
static mp_obj_t letu_line_two_junction(size_t n, const mp_obj_t *a)
{
    lf_reset();
    c_abort_tick();
    int sign = (int)mp_obj_get_int(a[0]);
    int target = (int)mp_obj_get_int(a[1]);
    int spdMin = (int)mp_obj_get_int(a[2]);
    int spdMax = (int)mp_obj_get_int(a[3]);
    float kp = (float)mp_obj_get_float(a[4]);
    float ki = (float)mp_obj_get_float(a[5]);
    float kd = (float)mp_obj_get_float(a[6]);
    int yuzhi = (int)mp_obj_get_int(a[7]);
    int delayed = (int)mp_obj_get_int(a[8]);
    float error = 0, errorLast = 0, I = 0;
    int idx = 0, jc = 0, inJ = 0;
    int64_t lastJ = 0;
    float addSpeed = (float)spdMin;
    while (jc < target) {
        int L = lf_val(2), R = lf_val(1);
        error = (s_line_mode == 0) ? (float)(L - R) : (float)(R - L);
        I += error;
        I = C_LIM(I, -1000.0f, 1000.0f);
        float In = C_I_NORM(I);
        float D = error - errorLast;
        float DIR = kp * error + ki * In + kd * D;
        errorLast = error;
        if (spdMax > spdMin && idx < spdMax - spdMin) idx++;
        addSpeed = (float)(spdMin + idx);
        c_run12((int)(addSpeed + DIR), (int)(addSpeed - DIR));
        int hit = 0;
        if (sign == 1) hit = c_on_line(R, yuzhi);
        else if (sign == 4) hit = c_on_line(L, yuzhi);
        else if (sign == 14) hit = c_on_line(R, yuzhi) && c_on_line(L, yuzhi);
        else if (sign == 104) hit = c_on_line(R, yuzhi) || c_on_line(L, yuzhi);
        int64_t now = esp_timer_get_time();
        if (hit) {
            if (!inJ && (now - lastJ) > 10000) { inJ = 1; jc++; lastJ = now; }
        } else inJ = 0;
        esp_rom_delay_us(1000);
    }
    if (delayed > 0) { c_run12((int)addSpeed, (int)addSpeed); c_wait_ms(delayed); }
    c_run12(0, 0);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_line_two_junction_obj, 9, 9, letu_line_two_junction);

static mp_obj_t letu_line_two_time(size_t n, const mp_obj_t *a)
{
    lf_reset();
    c_abort_tick();
    int spdMin = (int)mp_obj_get_int(a[0]);
    int spdMax = (int)mp_obj_get_int(a[1]);
    float kp = (float)mp_obj_get_float(a[2]);
    float ki = (float)mp_obj_get_float(a[3]);
    float kd = (float)mp_obj_get_float(a[4]);
    int offThr = (int)mp_obj_get_int(a[5]);
    int iTime = (int)mp_obj_get_int(a[6]);
    float error = 0, errorLast = 0, I = 0;
    int idx = 0, lastLight = 0, offCnt = 0, isOff = 0;
    float addSpeed = (float)spdMin;
    int thr = 50;
    int64_t t0 = esp_timer_get_time();
    while ((esp_timer_get_time() - t0) < (int64_t)iTime * 1000) {
        int L = lf_val(2), R = lf_val(1);
        if (c_on_line(L, thr)) lastLight = 1;
        if (c_on_line(R, thr)) lastLight = 2;
        if (!c_on_line(L, thr) && !c_on_line(R, thr)) {
            offCnt++;
            if (offCnt >= offThr && !isOff) isOff = 1;
        } else {
            offCnt = 0; isOff = 0; I = 0;
        }
        if (isOff) {
            int sc = 0;
            while (sc < 2000) {
                L = lf_val(2); R = lf_val(1);
                if (c_on_line(L, thr) || c_on_line(R, thr)) {
                    isOff = 0; offCnt = 0; addSpeed = (float)spdMin; I = 0;
                    break;
                }
                int sv = (int)C_LIM(addSpeed * 0.8f, 25.0f, 50.0f);
                if (lastLight == 1) c_run12(0, sv);
                else c_run12(sv, 0);
                sc++;
                esp_rom_delay_us(2000);
            }
            if (sc >= 2000) { c_run12(0, 0); c_wait_ms(200); offCnt = 0; }
        } else {
            error = (s_line_mode == 0) ? (float)(L - R) : (float)(R - L);
            I += error;
            I = C_LIM(I, -5.0f, 5.0f);
            float D = error - errorLast;
            float DIR = kp * error + (ki * I + kd * D);
            errorLast = error;
            if (spdMax > spdMin && idx < spdMax - spdMin) idx++;
            addSpeed = (float)(spdMin + idx);
            c_run12((int)(addSpeed + DIR), (int)(addSpeed - DIR));
            esp_rom_delay_us(2000);
        }
    }
    c_run12(0, 0);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_line_two_time_obj, 7, 7, letu_line_two_time);

/* ---------- 四光按时间 ---------- */
static mp_obj_t letu_line_four_time(size_t n, const mp_obj_t *a)
{
    lf_reset();
    c_abort_tick();
    int spdMin = (int)mp_obj_get_int(a[0]);
    int spdMax = (int)mp_obj_get_int(a[1]);
    float kp = (float)mp_obj_get_float(a[2]);
    float ki = (float)mp_obj_get_float(a[3]);
    float kd = (float)mp_obj_get_float(a[4]);
    int iTime = (int)mp_obj_get_int(a[5]);
    float error = 0, errorLast = 0, I = 0, addSpeed = (float)spdMin;
    int idx = 0;
    int64_t t0 = esp_timer_get_time();
    while ((esp_timer_get_time() - t0) < (int64_t)iTime * 1000) {
        int s0 = lf_val(0), s1 = lf_val(1);
        int s2 = lf_val(2), s3 = lf_val(3);
        int touchL = c_on_line(s3, 50), touchR = c_on_line(s0, 50);
        int isOff;
        if (touchL || touchR) { c_run12(22, 22); c_wait_ms(100); isOff = 1; }
        else isOff = 0;
        if (isOff) {
            int sc = 0;
            while (sc < 2000 && (esp_timer_get_time() - t0) < (int64_t)iTime * 1000) {
                int onL = c_on_line(lf_val(2), 50);
                int onR = c_on_line(lf_val(1), 50);
                if (onL || onR) { isOff = 0; addSpeed = (float)spdMin; I = 0; idx = 0; break; }
                int sv = (int)C_LIM(addSpeed * 0.85f, 22.0f, 50.0f);
                if (touchL) c_run12(0, sv); else c_run12(sv, 0);
                sc++;
                esp_rom_delay_us(2000);
            }
        } else {
            error = (s_line_mode == 0) ? (float)(s2 - s1) : (float)(s1 - s2);
            I += error;
            I = C_LIM(I, -5.0f, 5.0f);
            float D = error - errorLast;
            float DIR = kp * error + (ki * I + kd * D);
            errorLast = error;
            if (spdMax > spdMin && idx < spdMax - spdMin) idx++;
            addSpeed = (float)(spdMin + idx);
            c_run12((int)(addSpeed + DIR), (int)(addSpeed - DIR));
            esp_rom_delay_us(2000);
        }
    }
    c_run12(0, 0);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_line_four_time_obj, 6, 6, letu_line_four_time);

/* ---------- 四光数脱线（rodeCome） ---------- */
static mp_obj_t letu_line_four_rodecome(size_t n, const mp_obj_t *a)
{
    lf_reset();
    c_abort_tick();
    int sign = (int)mp_obj_get_int(a[0]);
    int target = (int)mp_obj_get_int(a[1]);
    int spdMin = (int)mp_obj_get_int(a[2]);
    int spdMax = (int)mp_obj_get_int(a[3]);
    float kp = (float)mp_obj_get_float(a[4]);
    float ki = (float)mp_obj_get_float(a[5]);
    float kd = (float)mp_obj_get_float(a[6]);
    int yuzhi = (int)mp_obj_get_int(a[7]);
    float distance = (float)mp_obj_get_float(a[8]);
    float wheelD = (n > 9) ? (float)mp_obj_get_float(a[9]) : 5.6f;
    float encPR = (n > 10) ? (float)mp_obj_get_float(a[10]) : 1040.0f;

    float error = 0, errorLast = 0, I = 0, addSpeed = (float)spdMin;
    int idx = 0, offCnt = 0, isOff = 0, wasOff = 0;
    int64_t lastCount = 0;
    while (offCnt < target) {
        int s0 = lf_val(0), s1 = lf_val(1);
        int s2 = lf_val(2), s3 = lf_val(3);
        int touchL = c_on_line(s3, yuzhi), touchR = c_on_line(s0, yuzhi);
        wasOff = isOff;
        if (touchL || touchR) {
            if (!wasOff) { c_run12(22, 22); c_wait_ms(50); }
            isOff = 1;
        } else isOff = 0;
        if (isOff && !wasOff) {
            int cond = 0;
            if (sign == 1) cond = touchR && !touchL;
            else if (sign == 4) cond = touchL && !touchR;
            else if (sign == 14) cond = touchL && touchR;
            else if (sign == 104) cond = touchL || touchR;
            int64_t now = esp_timer_get_time();
            if (cond && (now - lastCount) > 300000) {
                offCnt++;
                lastCount = now;
                if (offCnt >= target) { c_run12(0, 0); break; }
            }
        }
        if (isOff) {
            int sc = 0;
            while (sc < 2000) {
                int onL = c_on_line(lf_val(2), yuzhi);
                int onR = c_on_line(lf_val(1), yuzhi);
                if (onL || onR) { isOff = 0; addSpeed = (float)spdMin; I = 0; idx = 0; break; }
                int sv = (int)C_LIM(addSpeed, (float)spdMin, 50.0f);
                if (touchL) c_run12(0, sv); else c_run12(sv, 0);
                sc++;
                esp_rom_delay_us(1000);
            }
        } else {
            error = (s_line_mode == 0) ? (float)(s2 - s1) : (float)(s1 - s2);
            I += error;
            I = C_LIM(I, -5.0f, 5.0f);
            float D = error - errorLast;
            float DIR = kp * error + ki * I + kd * D;
            errorLast = error;
            if (spdMax > spdMin && idx < spdMax - spdMin) idx++;
            addSpeed = (float)(spdMin + idx);
            c_run12((int)(addSpeed + DIR), (int)(addSpeed - DIR));
            esp_rom_delay_us(2000);
        }
    }
    if (distance > 0) {
        c_drive_straight(1, spdMin, spdMin, 0.5f, 0.006f, 0.01f, distance, wheelD, encPR);
        c_run12(0, 0);
        letu_beep_ms(50, 1);
    }
    c_run12(0, 0);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_line_four_rodecome_obj, 9, 11, letu_line_four_rodecome);

/* ---------- 编码直线 / 刹车 ---------- */
static mp_obj_t letu_drive_straight(size_t n, const mp_obj_t *a)
{
    int forward = mp_obj_get_int(a[0]);
    int spdMin = (int)mp_obj_get_int(a[1]);
    int spdMax = (int)mp_obj_get_int(a[2]);
    float kp = (float)mp_obj_get_float(a[3]);
    float ki = (float)mp_obj_get_float(a[4]);
    float kd = (float)mp_obj_get_float(a[5]);
    float distance = (float)mp_obj_get_float(a[6]);
    float wheelD = (n > 7) ? (float)mp_obj_get_float(a[7]) : 5.6f;
    float encPR = (n > 8) ? (float)mp_obj_get_float(a[8]) : 1040.0f;
    int done = c_drive_straight(forward, spdMin, spdMax, kp, ki, kd, distance, wheelD, encPR);
    return mp_obj_new_int(done);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_drive_straight_obj, 7, 9, letu_drive_straight);

static mp_obj_t letu_encoder_brake(size_t n, const mp_obj_t *a)
{
    int finalSpeed = (int)mp_obj_get_int(a[0]);
    int backStep = (n > 1) ? (int)mp_obj_get_int(a[1]) : 1;
    int timeoutMs = (n > 2) ? (int)mp_obj_get_int(a[2]) : 20;
    int brakeSpeed = (int)C_LIM(-finalSpeed * 0.8f, -50.0f, 0.0f);
    int64_t target = c_enc_raw(0) - backStep;
    int64_t t0 = esp_timer_get_time();
    int64_t d;
    while (((d = c_enc_raw(0) - target) > 1 || d < -1) &&
           (esp_timer_get_time() - t0) < (int64_t)timeoutMs * 1000) {
        c_run12(brakeSpeed, brakeSpeed);
        esp_rom_delay_us(1000);
    }
    c_run12(0, 0);
    c_wait_ms(10);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_encoder_brake_obj, 1, 3, letu_encoder_brake);

/* ================= 第三批：encoder / 陀螺仪闭环下沉 C =================
 * 全部阻塞闭环在 C 里跑，Python 只传参数调一次。
 * 光值用 lf_val（A 组现采），航向读 core0 快照 s_snap.yaw / s_snap.gz。
 */
static float c_smooth(float x)
{
    if (x <= 0.0f) return 0.0f;
    if (x >= 1.0f) return 1.0f;
    return x * x * (3.0f - 2.0f * x);
}

static float c_yaw(void)
{
    float v;
    portENTER_CRITICAL(&s_snap_mux);
    v = s_snap.yaw;
    portEXIT_CRITICAL(&s_snap_mux);
    return v;
}

static float c_gz(void)
{
    float v;
    portENTER_CRITICAL(&s_snap_mux);
    v = s_snap.gz;
    portEXIT_CRITICAL(&s_snap_mux);
    return v;
}

/* ---------- 单电机转到目标编码数（EncMotorRunAngle） ---------- */
static mp_obj_t letu_enc_motor_count(size_t n, const mp_obj_t *a)
{
    int no = (int)mp_obj_get_int(a[0]);
    float kp = (float)mp_obj_get_float(a[1]);
    int maxSpd = (int)mp_obj_get_int(a[2]);
    int target = (int)mp_obj_get_int(a[3]);
    if (no < 1 || no > 4) return mp_const_none;

    lf_reset();
    int64_t startEnc = c_enc_raw(no - 1);
    int64_t lastEncValue = startEnc;
    int stuck = 0;
    int64_t lastCtrl = esp_timer_get_time();

    while (1) {
        c_abort_tick();
        int64_t now = esp_timer_get_time();
        if (now - lastCtrl < 10000) { esp_rom_delay_us(200); continue; }
        lastCtrl = now;

        int64_t curr = c_enc_raw(no - 1);
        int pulseErr = (int)(target - (curr - startEnc));

        if (curr == lastEncValue) { if (++stuck >= 50) break; }
        else stuck = 0;
        lastEncValue = curr;

        /* 收尾段：停稳复测 + 短脉冲修，最多 3 次 */
        if (abs(pulseErr) <= 24) {
            motor_apply(no, 0);
            c_wait_ms(60);
            pulseErr = (int)(target - (c_enc_raw(no - 1) - startEnc));
            for (int k = 0; k < 3 && abs(pulseErr) > 6; k++) {
                motor_apply(no, pulseErr > 0 ? 14 : -14);
                c_wait_ms(30);
                motor_apply(no, 0);
                c_wait_ms(60);
                pulseErr = (int)(target - (c_enc_raw(no - 1) - startEnc));
            }
            break;
        }

        int64_t nowPulse = curr - startEnc;
        int at = target < 0 ? -target : target;
        float progress = (float)(nowPulse < 0 ? -nowPulse : nowPulse) / ((float)at + 1.0f);
        float factor = 1.0f;
        if (progress < 0.2f) factor = 0.3f + 0.7f * (progress / 0.2f);
        else if (progress > 0.8f) factor = 0.3f + 0.7f * ((1.0f - progress) / 0.2f);

        int spd = (int)(kp * (float)pulseErr);
        if (spd > maxSpd) spd = maxSpd;
        if (spd < -maxSpd) spd = -maxSpd;
        float lim = (float)(spd < 0 ? -spd : spd);
        float lo = 12.0f * factor, hi = (float)maxSpd * factor;
        if (lim < lo) lim = lo;
        if (lim > hi) lim = hi;
        if (lim > (float)maxSpd) lim = (float)maxSpd;
        motor_apply(no, spd > 0 ? (int)lim : -(int)lim);
    }
    motor_apply(no, 0);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_enc_motor_count_obj, 4, 4, letu_enc_motor_count);

/* ---------- 按周长算的转体角度（EncoderPID_TurnAngle） ---------- */
/* 编码原地转角：逐行照搬 Arduino LetuEncoder::EncoderPID_TurnAngle。
 * 唯一换算：闭环内部一律读原始计数 c_enc_raw()（等价 getenc_count），
 * 不用带方向符号的快照 —— 自转时两轮一正一负，原始值相加才会抵消。 */
static mp_obj_t letu_enc_turn_angle(size_t n, const mp_obj_t *a)
{
    float KP = (float)mp_obj_get_float(a[0]);
    int maxSpeed = (int)mp_obj_get_int(a[1]);
    float angle = (float)mp_obj_get_float(a[2]);
    float wheelDiameter = (n > 3) ? (float)mp_obj_get_float(a[3]) : 5.6f;
    float wheelbase = (n > 4) ? (float)mp_obj_get_float(a[4]) : 15.4f;
    float encoderPerRotation = (n > 5) ? (float)mp_obj_get_float(a[5]) : 1040.0f;
    const float PI_F = 3.1415926f;
    const int MIN = 12, MAX = 100;

    lf_reset();
    esp_rom_delay_us(100);
    float cmPerEnc = (wheelDiameter * PI_F) / encoderPerRotation;
    int target = (int)fabsf((wheelbase * PI_F * angle / 360.0f) / cmPerEnc);
    if (target < 1) { c_run12(0, 0); return mp_const_none; }

    int cw = angle > 0;
    if (maxSpeed < MIN) maxSpeed = MIN;
    if (maxSpeed > MAX) maxSpeed = MAX;
    float acc = (float)target * 0.2f, dec = (float)target * 0.35f;

    int s1 = (int)c_enc_raw(0), s2 = (int)c_enc_raw(1);
    float e = 0, i = 0, d = 0, last = 0;

    for (;;) {
        int cur1, cur2, travel;
        c_abort_tick();
        cur1 = (int)c_enc_raw(0) - s1;
        cur2 = (int)c_enc_raw(1) - s2;
        travel = (abs(cur1) + abs(cur2)) / 2;
        if (travel >= target) break;

        int speed = MIN;
        float x;
        if ((float)travel < acc) {
            x = (float)travel / acc;
            speed = MIN + (int)((float)(maxSpeed - MIN) * c_smooth(x));
        } else if ((float)travel < (float)target - dec) {
            speed = maxSpeed;
        } else {
            x = (float)(target - travel) / dec;
            speed = MIN + (int)((float)(maxSpeed - MIN) * c_smooth(x));
        }
        speed = (int)C_LIM((float)speed, (float)MIN, (float)MAX);

        e = (float)(cur1 + cur2);
        i = C_LIM(i + e * 0.002f, -1.0f, 1.0f);
        d = e - last;
        last = e;
        float corr = C_LIM(KP * e + 0.3f * i + 0.02f * d, -4.0f, 4.0f);

        int L = cw ? speed : -speed;
        int R = cw ? -speed : speed;
        c_run12(L - (int)corr, R + (int)corr);
        esp_rom_delay_us(1000);
    }

    /* 到位校验：差速微调，|err|<=4 且稳定 200ms 收工（与原版一致） */
    {
        const float KPA = 1.5f;
        int64_t stableT = 0;
        for (;;) {
            c_abort_tick();
            int cur1 = (int)c_enc_raw(0) - s1;
            int cur2 = (int)c_enc_raw(1) - s2;
            int travel = (abs(cur1) + abs(cur2)) / 2;
            int err = travel - target;
            int fix = (int)C_LIM((float)err * KPA, -15.0f, 15.0f);
            if (abs(err) <= 4) {
                if (stableT == 0) stableT = esp_timer_get_time();
                else if (esp_timer_get_time() - stableT > 200000) break;
                c_run12(0, 0);
            } else {
                stableT = 0;
                int L = cw ? fix : -fix;
                int R = cw ? -fix : fix;
                c_run12(L, R);
            }
            esp_rom_delay_us(2000);
        }
    }
    c_run12(0, 0);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_enc_turn_angle_obj, 3, 6, letu_enc_turn_angle);

/* ---------- 编码直行 + 数路口（EncoderPID_move_Straightline_seeline） ---------- */
static mp_obj_t letu_enc_line_junction(size_t n_args, const mp_obj_t *a)
{
    int forward = (int)mp_obj_get_int(a[0]);
    int target = (int)mp_obj_get_int(a[1]);
    int spdMin = (int)mp_obj_get_int(a[2]);
    int spdMax = (int)mp_obj_get_int(a[3]);
    float kp = (float)mp_obj_get_float(a[4]);
    float ki = (float)mp_obj_get_float(a[5]);
    float kd = (float)mp_obj_get_float(a[6]);
    int lightID = (int)mp_obj_get_int(a[7]);
    int daOrxiao = (int)mp_obj_get_int(a[8]);
    int yuzhi = (int)mp_obj_get_int(a[9]);
    float distance = (float)mp_obj_get_float(a[10]);
    float wheelD = (n_args > 11) ? (float)mp_obj_get_float(a[11]) : 5.6f;
    float encPR = (n_args > 12) ? (float)mp_obj_get_float(a[12]) : 1040.0f;

    lf_reset();
    int running = 1, jc = 0, inJ = 0, accelCount = 0;
    int64_t lastJ = 0;
    int currentSpeed = spdMin;
    int encI = 0, errLast = 0;
    int maxSpeedActual = spdMax;
    if (maxSpeedActual < spdMin) maxSpeedActual = spdMin;
    if (maxSpeedActual > 100) maxSpeedActual = 100;

    int64_t startEnc1 = c_enc_raw(0), startEnc2 = c_enc_raw(1);

    while (running && jc < target) {
        c_abort_tick();
        int c1 = (int)(c_enc_raw(0) - startEnc1);
        int c2 = (int)(c_enc_raw(1) - startEnc2);
        int lv = lf_val(lightID);
        int detected = daOrxiao ? (lv > yuzhi) : (lv < yuzhi);
        int64_t now = esp_timer_get_time();

        if (detected) {
            if (!inJ && (now - lastJ) > 150000) {
                inJ = 1; jc++; lastJ = now;
                if (jc >= target) running = 0;
            }
        } else inJ = 0;

        if (accelCount < 30) {
            accelCount++;
            currentSpeed = spdMin + (maxSpeedActual - spdMin) * accelCount / 30;
            if (currentSpeed < spdMin) currentSpeed = spdMin;
            if (currentSpeed > maxSpeedActual) currentSpeed = maxSpeedActual;
        } else currentSpeed = maxSpeedActual;

        int err = c1 - c2;
        if (abs(err) < 2) { err = 0; encI = 0; }
        encI = (int)C_LIM((float)(encI + err), -10.0f, 10.0f);
        float D = (float)(err - errLast);
        float dirv = kp * err + ki * encI + kd * D;
        dirv = C_LIM(dirv, -25.0f, 25.0f);
        errLast = err;

        float L, R;
        if (forward) { L = currentSpeed - dirv; R = currentSpeed + dirv; }
        else { L = -currentSpeed - dirv; R = -currentSpeed + dirv; }
        c_run12((int)C_LIM(L, -100.0f, 100.0f), (int)C_LIM(R, -100.0f, 100.0f));
        c_wait_ms(5);
    }

    if (distance > 0 && jc >= target) {
        c_drive_straight(forward, spdMin, spdMin, 0.5f, 0.006f, 0.01f, distance, wheelD, encPR);
    }
    c_run12(0, 0);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_enc_line_junction_obj, 11, 13, letu_enc_line_junction);

/* ---------- 编码差速锁直行（单步，EncoderPID_StraightControl） ---------- */
static int s_sc_I, s_sc_errLast;
static mp_obj_t letu_enc_straight_step(size_t n, const mp_obj_t *a)
{
    int forward = (int)mp_obj_get_int(a[0]);
    int targetSpeed = (int)mp_obj_get_int(a[1]);
    float kp = (float)mp_obj_get_float(a[2]);
    float ki = (float)mp_obj_get_float(a[3]);
    float kd = (float)mp_obj_get_float(a[4]);
    targetSpeed = (int)C_LIM((float)targetSpeed, 0.0f, 100.0f);

    int e1 = (int)c_enc_raw(0), e2 = (int)c_enc_raw(1);
    int err = forward ? (e1 - e2) : (e2 - e1);
    s_sc_I = (int)C_LIM((float)(s_sc_I + err), -80.0f, 80.0f);
    int D = err - s_sc_errLast;
    s_sc_errLast = err;
    int dirv = (int)(kp * err + ki * s_sc_I + kd * D);

    int L, R;
    if (forward) { L = targetSpeed - dirv; R = targetSpeed + dirv; }
    else { L = -(targetSpeed + dirv); R = -(targetSpeed - dirv); }
    c_run12(L, R);
    c_wait_ms(2);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_enc_straight_step_obj, 5, 5, letu_enc_straight_step);

/* ---------- 双光电巡线，编码器算距离（linefollower_twolight_byEncoder） ---------- */
static mp_obj_t letu_enc_two_line(size_t n, const mp_obj_t *a)
{
    int spdMin = (int)mp_obj_get_int(a[0]);
    int spdMax = (int)mp_obj_get_int(a[1]);
    float kp = (float)mp_obj_get_float(a[2]);
    float ki = (float)mp_obj_get_float(a[3]);
    float kd = (float)mp_obj_get_float(a[4]);
    float distance = (float)mp_obj_get_float(a[5]);
    float wheelD = (n > 6) ? (float)mp_obj_get_float(a[6]) : 5.6f;
    float encPR = (n > 7) ? (float)mp_obj_get_float(a[7]) : 1040.0f;
    const float PI_F = 3.1415926f;

    lf_reset();
    float cmPerEnc = (wheelD * PI_F) / encPR;
    int target = (int)(fabsf(distance / cmPerEnc));
    if (target < 1) target = 1;

    int errLast = 0, I = 0;
    int64_t s1 = c_enc_raw(0), s2 = c_enc_raw(1);
    int traveled = 0;
    int ACCEL = (int)(target * 0.25f);
    int DEC_START = (int)(target * 0.75f);
    int white = s_line_mode ? 1 : 0;

    while (traveled < target) {
        c_abort_tick();
        int L = lf_val(2), R = lf_val(1);
        int error = white ? (R - L) : (L - R);
        I = (int)C_LIM((float)(I + error), -1000.0f, 1000.0f);
        int D = error - errLast;
        float dirv = kp * error + (ki * I + kd * D);
        dirv = C_LIM(dirv, -35.0f, 35.0f);
        errLast = error;

        float ratio;
        if (traveled <= ACCEL) ratio = c_smooth((float)traveled / (float)(ACCEL ? ACCEL : 1));
        else if (traveled >= DEC_START) {
            int span = target - DEC_START;
            ratio = c_smooth(1.0f - (float)(traveled - DEC_START) / (float)(span ? span : 1));
        } else ratio = 1.0f;

        int addSpeed = (int)(spdMin + (spdMax - spdMin) * ratio);
        if (addSpeed < spdMin) addSpeed = spdMin;
        if (addSpeed > spdMax) addSpeed = spdMax;

        c_run12((int)(addSpeed + dirv), (int)(addSpeed - dirv));
        esp_rom_delay_us(1000);

        int c1 = (int)(c_enc_raw(0) - s1);
        int c2 = (int)(c_enc_raw(1) - s2);
        traveled = (c1 + c2) / 2;
    }
    c_run12(0, 0);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_enc_two_line_obj, 6, 8, letu_enc_two_line);

/* ---------- 陀螺仪原地转向（gyroPID_TurnAngle） ---------- */
static mp_obj_t letu_gyro_turn(size_t n_args, const mp_obj_t *a)
{
    float kp = (float)mp_obj_get_float(a[0]);
    float ki = (float)mp_obj_get_float(a[1]);
    float kd = (float)mp_obj_get_float(a[2]);
    float maxTurnRate = (float)mp_obj_get_float(a[3]);
    float targetAngle = (float)mp_obj_get_float(a[4]);
    int maxPwm = (n_args > 5) ? (int)mp_obj_get_int(a[5]) : 100;

    const float TAR_SPEED_GAIN = 0.95f, RATE_ERR_GAIN = 0.08f;
    const float MIN_TURN_RATE = 10.0f, ANGLE_THRESHOLD = 2.5f, ALPHA = 0.2f;
    const float ANG_INT_LIMIT = 60.0f;
    const int64_t MAX_RUN_TIME = 5000000, UPDATE_US = 10000, STABLE_US = 80000;

    if (!s_gyro_ok) mp_raise_ValueError(MP_ERROR_TEXT("gyro not init: put InitGyro first"));
    if (fabsf(targetAngle) < 0.01f) { c_run12(0, 0); return mp_const_none; }
    if (maxTurnRate < 0) maxTurnRate = -maxTurnRate;

    float startAngle = c_yaw();
    float lastErr = 0, integ = 0, filt = c_gz();
    int64_t lastCtrl = esp_timer_get_time();
    int64_t t0 = lastCtrl;
    int lock = 0;
    int64_t lockT = 0;
    /* 看门狗：一直在给电但 yaw 半点不动，说明采样停了或电机没推起来。
     * 先加力破静摩擦，连续几次还不动才收工，避免“块跑完了车没转”。 */
    float yawRef = startAngle;
    int64_t yawRefT = t0;
    int stuckN = 0;

    while (1) {
        c_abort_tick();
        int64_t now = esp_timer_get_time();
        if (now - t0 > MAX_RUN_TIME) break;
        if (now - lastCtrl < UPDATE_US) { esp_rom_delay_us(200); continue; }
        float dt = (float)(now - lastCtrl) / 1000000.0f;
        lastCtrl = now;

        float raw = c_gz();
        filt = ALPHA * raw + (1.0f - ALPHA) * filt;
        float yawNow = c_yaw();
        float currAngle = yawNow - startAngle;
        float angleErr = targetAngle - currAngle;
        float absErr = fabsf(angleErr);

        if (fabsf(yawNow - yawRef) > 0.3f) { yawRef = yawNow; yawRefT = now; stuckN = 0; }
        else if (now - yawRefT > 200000) {
            if (++stuckN >= 3) break;      /* 加力三次仍不动：认定推不动，收工 */
            yawRefT = now;
        }

        /* 收尾限速：离目标越近，给的目标角速度越低，避免冲过头再反向来回摆 */
        float rateLimit = maxTurnRate;
        if (absErr < 30.0f) {
            float rl = absErr * 4.0f;
            if (rl < 8.0f) rl = 8.0f;
            if (rl < rateLimit) rateLimit = rl;
        }
        if (absErr < 8.0f) {
            float rl2 = absErr * 2.5f;
            if (rl2 < 5.0f) rl2 = 5.0f;
            if (rl2 < rateLimit) rateLimit = rl2;
        }

        integ += angleErr * dt;
        integ = C_LIM(integ, -ANG_INT_LIMIT, ANG_INT_LIMIT);
        float deriv = (angleErr - lastErr) / dt;
        float targetRate = kp * angleErr + ki * integ + kd * deriv;
        targetRate = C_LIM(targetRate, -rateLimit, rateLimit);

        /* 最小转速只为克服死区：离目标还远才给 */
        if (absErr > 12.0f) {
            if (targetAngle > 0) { if (targetRate < MIN_TURN_RATE) targetRate = MIN_TURN_RATE; }
            else { if (targetRate > -MIN_TURN_RATE) targetRate = -MIN_TURN_RATE; }
        }
        lastErr = angleErr;

        float rateErr = targetRate - filt;
        float pwmRaw = targetRate * TAR_SPEED_GAIN + rateErr * RATE_ERR_GAIN;
        int pwm = (int)pwmRaw;
        if (pwm > maxPwm) pwm = maxPwm;
        if (pwm < -maxPwm) pwm = -maxPwm;
        /* 起步/卡住加力：raw 输出没有死区补偿，pwm 太小时电机干脆不转，
         * 表现就是“块跑完了车没转过” */
        {
            int boost = (now - t0 < 80000) ? 24 : 0;
            if (stuckN > 0) { int b2 = 26 + 10 * stuckN; if (b2 > boost) boost = b2; }
            if (pwm > 0 && pwm < boost) pwm = boost;
            else if (pwm < 0 && pwm > -boost) pwm = -boost;
            if (pwm > maxPwm) pwm = maxPwm;
            if (pwm < -maxPwm) pwm = -maxPwm;
        }
        c_run12_raw(pwm, -pwm);

        if (fabsf(angleErr) <= ANGLE_THRESHOLD) {
            if (!lock) { lock = 1; lockT = now; integ = 0; }
            else if (now - lockT >= STABLE_US) break;
        } else lock = 0;
    }
    c_run12(0, 0);
    c_wait_ms(50);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_gyro_turn_obj, 5, 6, letu_gyro_turn);

/* ---------- 陀螺仪转向（定一侧轮，gyroPID_TurnAngleWheel） ---------- */
static mp_obj_t letu_gyro_turn_wheel(size_t n, const mp_obj_t *a)
{
    float kp = (float)mp_obj_get_float(a[0]);
    float ki = (float)mp_obj_get_float(a[1]);
    float kd = (float)mp_obj_get_float(a[2]);
    float maxTurnRate = (float)mp_obj_get_float(a[3]);
    float targetAngle = (float)mp_obj_get_float(a[4]);
    int side = (int)mp_obj_get_int(a[5]);

    const float TAR_SPEED_GAIN = 0.95f, RATE_ERR_GAIN = 0.08f;
    const float MIN_TURN_RATE = 10.0f, ANGLE_THRESHOLD = 2.5f, ALPHA = 0.2f;
    const float ANG_INT_LIMIT = 60.0f, MAX_PWM = 100.0f;
    const int64_t MAX_RUN_TIME = 5000000, UPDATE_US = 10000, STABLE_US = 80000;

    if (!s_gyro_ok) mp_raise_ValueError(MP_ERROR_TEXT("gyro not init: put InitGyro first"));
    if (fabsf(targetAngle) < 0.01f) { c_run12(0, 0); return mp_const_none; }
    if (maxTurnRate < 0) maxTurnRate = -maxTurnRate;

    float startAngle = c_yaw();
    float lastErr = 0, integ = 0, filt = c_gz();
    int64_t lastCtrl = esp_timer_get_time();
    int64_t t0 = lastCtrl;
    int lock = 0;
    int64_t lockT = 0;
    float yawRef = startAngle;
    int64_t yawRefT = t0;
    int stuckN = 0;

    while (1) {
        c_abort_tick();
        int64_t now = esp_timer_get_time();
        if (now - t0 > MAX_RUN_TIME) break;
        if (now - lastCtrl < UPDATE_US) { esp_rom_delay_us(200); continue; }
        float dt = (float)(now - lastCtrl) / 1000000.0f;
        lastCtrl = now;

        float raw = c_gz();
        filt = ALPHA * raw + (1.0f - ALPHA) * filt;
        float yawNow = c_yaw();
        float currAngle = yawNow - startAngle;
        float angleErr = targetAngle - currAngle;
        float absErr = fabsf(angleErr);

        if (fabsf(yawNow - yawRef) > 0.3f) { yawRef = yawNow; yawRefT = now; stuckN = 0; }
        else if (now - yawRefT > 200000) {
            if (++stuckN >= 3) break;      /* 加力三次仍不动：认定推不动，收工 */
            yawRefT = now;
        }

        float rateLimit = maxTurnRate;
        if (absErr < 30.0f) {
            float rl = absErr * 4.0f;
            if (rl < 8.0f) rl = 8.0f;
            if (rl < rateLimit) rateLimit = rl;
        }
        if (absErr < 8.0f) {
            float rl2 = absErr * 2.5f;
            if (rl2 < 5.0f) rl2 = 5.0f;
            if (rl2 < rateLimit) rateLimit = rl2;
        }

        integ += angleErr * dt;
        integ = C_LIM(integ, -ANG_INT_LIMIT, ANG_INT_LIMIT);
        float deriv = (angleErr - lastErr) / dt;
        float targetRate = kp * angleErr + ki * integ + kd * deriv;
        targetRate = C_LIM(targetRate, -rateLimit, rateLimit);

        if (absErr > 12.0f) {
            if (targetAngle > 0) { if (targetRate < MIN_TURN_RATE) targetRate = MIN_TURN_RATE; }
            else { if (targetRate > -MIN_TURN_RATE) targetRate = -MIN_TURN_RATE; }
        }
        lastErr = angleErr;

        float rateErr = targetRate - filt;
        float pwmRaw = targetRate * TAR_SPEED_GAIN + rateErr * RATE_ERR_GAIN;
        int pwm = (int)C_LIM(pwmRaw, -MAX_PWM, MAX_PWM);
        /* 起步/卡住加力（同 gyro_turn） */
        {
            int boost = (now - t0 < 80000) ? 24 : 0;
            if (stuckN > 0) { int b2 = 26 + 10 * stuckN; if (b2 > boost) boost = b2; }
            if (pwm > 0 && pwm < boost) pwm = boost;
            else if (pwm < 0 && pwm > -boost) pwm = -boost;
            pwm = (int)C_LIM((float)pwm, -MAX_PWM, MAX_PWM);
        }
        if (side == 0) c_run12_raw(0, -pwm);
        else c_run12_raw(pwm, 0);

        if (fabsf(angleErr) <= ANGLE_THRESHOLD) {
            if (!lock) { lock = 1; lockT = now; integ = 0; }
            else if (now - lockT >= STABLE_US) break;
        } else lock = 0;
    }
    c_run12(0, 0);
    c_wait_ms(50);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_gyro_turn_wheel_obj, 6, 6, letu_gyro_turn_wheel);

/* ---------- 陀螺仪锁航向直行（gyroPidStraight） ---------- */
static mp_obj_t letu_gyro_straight(size_t n, const mp_obj_t *a)
{
    int forward = (int)mp_obj_get_int(a[0]);
    int spdMin = (int)mp_obj_get_int(a[1]);
    int spdMax = (int)mp_obj_get_int(a[2]);
    float kp = (float)mp_obj_get_float(a[3]);
    float ki = (float)mp_obj_get_float(a[4]);
    float kd = (float)mp_obj_get_float(a[5]);
    float distance = (float)mp_obj_get_float(a[6]);
    float wheelD = (n > 7) ? (float)mp_obj_get_float(a[7]) : 5.6f;
    float encPR = (n > 8) ? (float)mp_obj_get_float(a[8]) : 1040.0f;
    const float PI_F = 3.1415926f;

    lf_reset();
    float cmPerEnc = (wheelD * PI_F) / encPR;
    int target = (int)(fabsf(distance / cmPerEnc));
    if (target <= 0) { c_run12(0, 0); return mp_const_none; }

    int maxSpeedActual = spdMax;
    if (maxSpeedActual < spdMin) maxSpeedActual = spdMin;
    if (maxSpeedActual > 100) maxSpeedActual = 100;

    int accEnc = (int)(target * 0.25f), decEnc = (int)(target * 0.25f);
    int uni = target - accEnc - decEnc;
    if (uni < 0) {
        float r = 1.0f / 0.5f;
        accEnc = (int)(accEnc * r);
        decEnc = (int)(decEnc * r);
        uni = 0;
    }

    int64_t s1 = c_enc_raw(0), s2 = c_enc_raw(1);
    int traveled = 0;
    int64_t lastCtrl = 0, t0 = esp_timer_get_time(), lastDt = t0;
    float filtYaw = c_yaw();
    float targetYaw = filtYaw;
    float errLast = 0, integ = 0;
    float iLimit = maxSpeedActual * 0.3f, dLimit = maxSpeedActual * 0.5f;
    float dirSign = forward ? 1.0f : -1.0f;
    int curSpeed = spdMin;

    while (traveled < target) {
        c_abort_tick();
        int64_t now = esp_timer_get_time();
        if (now - t0 > 10000000) break;
        if (now - lastCtrl < 5000) { esp_rom_delay_us(200); continue; }
        float dt = (float)(now - lastDt) / 1000000.0f;
        dt = C_LIM(dt, 0.004f, 0.05f);
        lastDt = now;
        lastCtrl = now;

        filtYaw = 0.2f * c_yaw() + 0.8f * filtYaw;

        int c1 = (int)(c_enc_raw(0) - s1);
        int c2 = (int)(c_enc_raw(1) - s2);
        traveled = (int)((dirSign * c1 + dirSign * c2) / 2.0f);
        int remaining = target - traveled;

        if (traveled < accEnc) curSpeed = (int)(spdMin + (maxSpeedActual - spdMin) * c_smooth((float)traveled / (float)(accEnc ? accEnc : 1)));
        else if (traveled < accEnc + uni) curSpeed = maxSpeedActual;
        else curSpeed = (int)(spdMin + (maxSpeedActual - spdMin) * c_smooth((float)remaining / (float)(decEnc ? decEnc : 1)));
        curSpeed = (int)C_LIM((float)curSpeed, (float)spdMin, 100.0f);

        float angleErr = filtYaw - targetYaw;
        float P = kp * angleErr;
        if (ki > 1e-6f) {
            integ += angleErr * dt;
            float iOut = C_LIM(ki * integ, -iLimit, iLimit);
            integ = iOut / ki;
        } else integ = 0.0f;
        float II = ki * integ;
        float D = (angleErr - errLast) / dt;
        errLast = angleErr;
        float DD = C_LIM(kd * D, -dLimit, dLimit);
        float dirv = P + II + DD;

        float base = dirSign * curSpeed;
        c_run12((int)C_LIM(base - dirv, -100.0f, 100.0f), (int)C_LIM(base + dirv, -100.0f, 100.0f));
    }
    c_run12(0, 0);
    c_wait_ms(50);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_gyro_straight_obj, 7, 9, letu_gyro_straight);

/* ---------- 陀螺仪锁航向 + 数路口（gyroPidStraightUntilLine） ---------- */
static mp_obj_t letu_gyro_straight_until(size_t n_args, const mp_obj_t *a)
{
    int forward = (int)mp_obj_get_int(a[0]);
    int targetJ = (int)mp_obj_get_int(a[1]);
    int spdMin = (int)mp_obj_get_int(a[2]);
    int spdMax = (int)mp_obj_get_int(a[3]);
    float kp = (float)mp_obj_get_float(a[4]);
    float ki = (float)mp_obj_get_float(a[5]);
    float kd = (float)mp_obj_get_float(a[6]);
    int lightID = (int)mp_obj_get_int(a[7]);
    int detMode = (int)mp_obj_get_int(a[8]);
    int yuzhi = (int)mp_obj_get_int(a[9]);
    float distance = (float)mp_obj_get_float(a[10]);
    float wheelD = (n_args > 11) ? (float)mp_obj_get_float(a[11]) : 5.6f;
    float encPR = (n_args > 12) ? (float)mp_obj_get_float(a[12]) : 1040.0f;

    lf_reset();
    int maxSpeedActual = spdMax;
    if (maxSpeedActual < spdMin) maxSpeedActual = spdMin;
    if (maxSpeedActual > 100) maxSpeedActual = 100;

    float filtYaw = c_yaw();
    float targetYaw = filtYaw;
    float errLast = 0, integ = 0;
    float iLimit = maxSpeedActual * 0.3f, dLimit = maxSpeedActual * 0.5f;
    float dirSign = forward ? 1.0f : -1.0f;
    int curSpeed = spdMin;

    int64_t s1 = c_enc_raw(0), s2 = c_enc_raw(1);
    int jc = 0, inJ = 0;
    int64_t lastJ = 0, lastCtrl = 0, t0 = esp_timer_get_time(), lastDt = t0;

    while (jc < targetJ) {
        c_abort_tick();
        int64_t now = esp_timer_get_time();
        if (now - t0 > 30000000) break;

        int c1 = (int)(c_enc_raw(0) - s1);
        int c2 = (int)(c_enc_raw(1) - s2);
        int traveled = (int)((dirSign * c1 + dirSign * c2) / 2.0f);

        if (now - lastCtrl >= 5000) {
            lastCtrl = now;
            float dt = (float)(now - lastDt) / 1000000.0f;
            dt = C_LIM(dt, 0.004f, 0.05f);
            lastDt = now;

            if (traveled < 200) curSpeed = (int)(spdMin + (maxSpeedActual - spdMin) * c_smooth((float)traveled / 200.0f));
            else curSpeed = maxSpeedActual;
            curSpeed = (int)C_LIM((float)curSpeed, (float)spdMin, 100.0f);

            filtYaw = 0.2f * c_yaw() + 0.8f * filtYaw;
            float angleErr = filtYaw - targetYaw;
            float P = kp * angleErr;
            if (ki > 1e-6f) {
                integ += angleErr * dt;
                float iOut = C_LIM(ki * integ, -iLimit, iLimit);
                integ = iOut / ki;
            } else integ = 0.0f;
            float II = ki * integ;
            float D = (angleErr - errLast) / dt;
            errLast = angleErr;
            float DD = C_LIM(kd * D, -dLimit, dLimit);
            float dirv = P + II + DD;

            float base = dirSign * curSpeed;
            c_run12((int)C_LIM(base - dirv, -100.0f, 100.0f), (int)C_LIM(base + dirv, -100.0f, 100.0f));
        }

        int lv = lf_val(lightID);
        int det = detMode == 0 ? (lv < yuzhi) : (lv > yuzhi);
        if (det) {
            if (!inJ && (now - lastJ) > 150000) {
                inJ = 1; jc++; lastJ = now;
                if (jc >= targetJ) break;
            }
        } else inJ = 0;

        esp_rom_delay_us(1000);
    }

    if (distance > 0 && jc >= targetJ) {
        c_drive_straight(forward, spdMin, spdMin, 0.5f, 0.01f, 0.1f, distance, wheelD, encPR);
    }
    c_run12(0, 0);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_gyro_straight_until_obj, 11, 13, letu_gyro_straight_until);

/* ---------- 陀螺仪单步直行（IMU_StraightControl，主循环反复调） ---------- */
static float s_imu_targetYaw, s_imu_filtYaw, s_imu_errLast, s_imu_I;
static int64_t s_imu_lastCtrl, s_imu_lastDt;
static int s_imu_needReset = 1;

static mp_obj_t letu_imu_straight(size_t n, const mp_obj_t *a)
{
    int forward = (int)mp_obj_get_int(a[0]);
    int targetSpeed = (int)mp_obj_get_int(a[1]);
    float kp = (float)mp_obj_get_float(a[2]);
    float ki = (float)mp_obj_get_float(a[3]);
    float kd = (float)mp_obj_get_float(a[4]);

    int64_t now = esp_timer_get_time();
    if (targetSpeed == -1) {
        s_imu_needReset = 1;
        c_run12(0, 0);
        return mp_const_none;
    }
    if (s_imu_needReset) {
        s_imu_targetYaw = c_yaw();
        s_imu_filtYaw = s_imu_targetYaw;
        s_imu_lastCtrl = now;
        s_imu_lastDt = now;
        s_imu_errLast = 0;
        s_imu_I = 0;
        s_imu_needReset = 0;
        return mp_const_none;
    }
    if (now - s_imu_lastCtrl < 5000) return mp_const_none;

    float dt = (float)(now - s_imu_lastDt) / 1000000.0f;
    dt = C_LIM(dt, 0.004f, 0.05f);
    s_imu_lastDt = now;
    s_imu_lastCtrl = now;

    s_imu_filtYaw = 0.3f * c_yaw() + 0.7f * s_imu_filtYaw;
    float dirSign = forward ? 1.0f : -1.0f;
    targetSpeed = (int)C_LIM((float)targetSpeed, 0.0f, 100.0f);

    const float P_LIM = 100.0f * 0.8f, I_LIM = 100.0f * 0.3f, D_LIM = 100.0f * 0.5f;
    float angleErr = s_imu_filtYaw - s_imu_targetYaw;
    float P = C_LIM(kp * angleErr, -P_LIM, P_LIM);
    if (ki > 1e-6f) {
        if (fabsf(angleErr) > 0.2f) s_imu_I += angleErr * dt;
        float iOut = C_LIM(ki * s_imu_I, -I_LIM, I_LIM);
        s_imu_I = iOut / ki;
    } else s_imu_I = 0;
    float II = ki * s_imu_I;
    float D = (angleErr - s_imu_errLast) / dt;
    s_imu_errLast = angleErr;
    float DD = C_LIM(kd * D, -D_LIM, D_LIM);
    float dirv = P + II + DD;

    float base = dirSign * targetSpeed;
    float maxDelta = fabsf(base) * 0.6f;
    float delta = C_LIM(dirv, -maxDelta, maxDelta);
    c_run12((int)C_LIM(base - delta, -100.0f, 100.0f), (int)C_LIM(base + delta, -100.0f, 100.0f));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_imu_straight_obj, 5, 5, letu_imu_straight);

static mp_obj_t letu_imu_reset(void)
{
    s_imu_needReset = 1;
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(letu_imu_reset_obj, letu_imu_reset);

/* ---------- 两驱绕外侧轮公转（twoWheelRotateAroundSide） ---------- */
static mp_obj_t letu_two_wheel_orbit(size_t n_args, const mp_obj_t *a)
{
    float angleDeg = (float)mp_obj_get_float(a[0]);
    float radius = (float)mp_obj_get_float(a[1]);
    float speed = (float)mp_obj_get_float(a[2]);
    float kp = (float)mp_obj_get_float(a[3]);
    float ki = (float)mp_obj_get_float(a[4]);
    float kd = (float)mp_obj_get_float(a[5]);
    int side = (int)mp_obj_get_int(a[6]);
    float radiusK = (float)mp_obj_get_float(a[7]);
    float wheelbase = (n_args > 8) ? (float)mp_obj_get_float(a[8]) : 15.4f;

    float absAngle = fabsf(angleDeg);
    if (absAngle < 1.0f) return mp_const_none;

    float D = wheelbase / 2.0f + fabsf(radius);
    float r_in = fabsf(radius);
    float r_out = D + wheelbase / 2.0f;
    float ratio = r_out > 0.01f ? (r_in / r_out) : 0.0f;
    ratio = C_LIM(ratio, 0.0f, 0.95f) * radiusK;
    ratio = C_LIM(ratio, 0.0f, 0.95f);

    float dirSign = speed >= 0 ? 1.0f : -1.0f;
    float targetAngle = absAngle * (dirSign * side);

    float startYaw = c_yaw();
    float acc = 0.0f, lastYaw = startYaw, integ = 0, errLast = 0;
    int64_t lastTime = esp_timer_get_time();
    float spd = C_LIM(fabsf(speed), 0.0f, 100.0f);
    if (spd < 1.0f) spd = 1.0f;
    int64_t startTime = esp_timer_get_time();
    int64_t maxRun = (int64_t)(3000 + (int)(absAngle * 30)) * 1000;

    while (1) {
        c_abort_tick();
        int64_t now = esp_timer_get_time();
        if (now - startTime > maxRun) break;

        float nowYaw = c_yaw();
        acc += (nowYaw - lastYaw);
        lastYaw = nowYaw;

        float err = targetAngle - acc;
        float absErr = fabsf(err);

        float dt = (float)(now - lastTime) / 1000000.0f;
        dt = C_LIM(dt, 0.001f, 0.05f);
        lastTime = now;

        float P = kp * err;
        if (absErr < 30.0f) integ = C_LIM(integ + err * dt, -50.0f, 50.0f);
        else integ = 0;
        float I = ki * integ;
        float DT = kd * (err - errLast) / dt;
        errLast = err;

        float pidOut = P + I + DT;
        float rot = C_LIM(pidOut, -1.0f, 1.0f);
        if (absErr > 2.0f && fabsf(rot) < 0.15f) rot = err > 0 ? 0.15f : -0.15f;

        float outer = rot * spd;
        float inner = outer * ratio;
        if (fabsf(outer) < 1.0f) { outer = 0; inner = 0; }
        if (absErr < 10.0f) { outer *= 0.85f; inner *= 0.85f; }

        int L, R;
        if (side > 0) { L = (int)outer; R = (int)inner; }
        else { R = -(int)outer; L = -(int)inner; }
        c_run12_raw((int)C_LIM((float)L, -100.0f, 100.0f), (int)C_LIM((float)R, -100.0f, 100.0f));
        esp_rom_delay_us(2000);

        if (absErr <= 2.0f) {
            integ = 0;
            c_run12(0, 0);
            c_wait_ms(30);
            float confirm = c_yaw();
            acc += (confirm - lastYaw);
            lastYaw = confirm;
            if (fabsf(targetAngle - acc) <= 3.0f) break;
        }
    }
    c_run12(0, 0);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_two_wheel_orbit_obj, 8, 9, letu_two_wheel_orbit);

/* letu.tick_hz() -> FreeRTOS tick 频率（100 表示 pdMS_TO_TICKS(5)==0，采样任务会空转） */
static mp_obj_t letu_tick_hz(void)
{
    return mp_obj_new_int(configTICK_RATE_HZ);
}
static MP_DEFINE_CONST_FUN_OBJ_0(letu_tick_hz_obj, letu_tick_hz);

/* letu.task_stats() -> (started, period_ms, loops, jitter_max_us, work_max_us, mpu_err) */
static mp_obj_t letu_task_stats(void)
{
    mp_obj_t r[6] = {
        mp_obj_new_int(s_task_started ? 1 : 0),
        mp_obj_new_int(SENSOR_PERIOD_MS),
        mp_obj_new_int((mp_int_t)s_loops),
        mp_obj_new_int((mp_int_t)s_jitter_max_us),
        mp_obj_new_int((mp_int_t)s_work_max_us),
        mp_obj_new_int((mp_int_t)s_mpu_err),
    };
    return mp_obj_new_tuple(6, r);
}
static MP_DEFINE_CONST_FUN_OBJ_0(letu_task_stats_obj, letu_task_stats);

/* letu.encinfo() -> (install_err, [add_err 8], [hits 8], [pcnt_err 4]) */
static mp_obj_t letu_encinfo(void)
{
    enc_init_once();
    mp_obj_t aerr[8], hits[8], perr[4];
    for (int i = 0; i < 8; i++) {
        aerr[i] = mp_obj_new_int(s_add_err[i]);
        hits[i] = mp_obj_new_int((mp_int_t)s_hits[i]);
    }
    for (int i = 0; i < 4; i++) perr[i] = mp_obj_new_int(s_pcnt_err[i]);
    mp_obj_t r[4] = {
        mp_obj_new_int(s_enc_dbg[0]), mp_obj_new_list(8, aerr), mp_obj_new_list(8, hits),
        mp_obj_new_list(4, perr),
    };
    return mp_obj_new_tuple(4, r);
}
static MP_DEFINE_CONST_FUN_OBJ_0(letu_encinfo_obj, letu_encinfo);

static volatile int32_t s_st_cnt = 0;
static void IRAM_ATTR st_isr(void *arg) { (void)arg; s_st_cnt++; }

static mp_obj_t letu_selftest(size_t n_args, const mp_obj_t *args)
{
    int pin = n_args > 0 ? (int)mp_obj_get_int(args[0]) : 45;
    int n = n_args > 1 ? (int)mp_obj_get_int(args[1]) : 100;
    if (n < 1 || n > 2000) mp_raise_ValueError(MP_ERROR_TEXT("n 1..2000"));

    s_st_cnt = 0;
    int e_install = (int)gpio_install_isr_service(0);

    gpio_config_t io = {
        .pin_bit_mask = (1ULL << pin),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_ANYEDGE,
    };
    gpio_config(&io);
    int e_add = (int)gpio_isr_handler_add((gpio_num_t)pin, st_isr, NULL);

    gpio_set_direction((gpio_num_t)pin, GPIO_MODE_INPUT_OUTPUT);
    for (int i = 0; i < n; i++) {
        gpio_set_level((gpio_num_t)pin, 1);
        esp_rom_delay_us(600);
        gpio_set_level((gpio_num_t)pin, 0);
        esp_rom_delay_us(600);
    }
    gpio_set_direction((gpio_num_t)pin, GPIO_MODE_INPUT);
    gpio_isr_handler_remove((gpio_num_t)pin);

    mp_obj_t r[3] = { mp_obj_new_int(e_install), mp_obj_new_int(e_add), mp_obj_new_int((mp_int_t)s_st_cnt) };
    return mp_obj_new_tuple(3, r);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_selftest_obj, 0, 2, letu_selftest);

static mp_obj_t letu_encdbg(void)
{
    enc_init_once();
    mp_obj_t r[3] = {
        mp_obj_new_int(s_enc_dbg[0]), mp_obj_new_int(s_enc_dbg[1]), mp_obj_new_int(s_enc_dbg[2]),
    };
    return mp_obj_new_tuple(3, r);
}
static MP_DEFINE_CONST_FUN_OBJ_0(letu_encdbg_obj, letu_encdbg);

/* letu.gyro_info() -> (ok, whoami, err, bias_z*1000, yaw*100) */
static mp_obj_t letu_gyro_info(void)
{
    mp_obj_t r[5] = {
        mp_obj_new_int(s_gyro_ok ? 1 : 0),
        mp_obj_new_int(s_gyro_who),
        mp_obj_new_int(s_gyro_err),
        mp_obj_new_int((mp_int_t)(s_gbias[2] * 1000.0f)),
        mp_obj_new_int((mp_int_t)(s_snap.yaw * 100.0f)),
    };
    return mp_obj_new_tuple(5, r);
}
static MP_DEFINE_CONST_FUN_OBJ_0(letu_gyro_info_obj, letu_gyro_info);

/* ---------------- 蜂鸣器（对应 MC_SPEAKER，2700Hz 方波，纯 GPIO） ---------------- */
static mp_obj_t letu_beep(size_t n_args, const mp_obj_t *args)
{
    int ms    = n_args > 0 ? (int)mp_obj_get_int(args[0]) : 100;
    int times = n_args > 1 ? (int)mp_obj_get_int(args[1]) : 1;
    int freq  = n_args > 2 ? (int)mp_obj_get_int(args[2]) : 2700;
    if (ms < 1) ms = 1;
    if (times < 1) times = 1;
    if (freq < 100) freq = 100;

    gpio_config_t io = {
        .pin_bit_mask = 1ULL << 45,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);

    uint32_t half = (uint32_t)(500000 / freq);
    for (int k = 0; k < times; k++) {
        int64_t t_end = esp_timer_get_time() + (int64_t)ms * 1000;
        while (esp_timer_get_time() < t_end) {
            gpio_set_level((gpio_num_t)45, 1);
            esp_rom_delay_us(half);
            gpio_set_level((gpio_num_t)45, 0);
            esp_rom_delay_us(half);
        }
        if (k != times - 1) vTaskDelay(pdMS_TO_TICKS(50));
    }
    gpio_set_level((gpio_num_t)45, 0);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_beep_obj, 0, 3, letu_beep);

/* ---------------- 长按 BOOT(GPIO0) 中断运行中的 Python 任务 ----------------
   原来盯的是 D46(GPIO46)，但它同时是菜单的"确定/返回"键，长按判定和菜单
   长按返回会互相干扰。改为盯 BOOT(GPIO0)：这个脚只在"任务正在运行"期间
   被采样（letu.abort(True) 才使能），而任务运行时菜单主循环并不读按键，
   所以不会和"上/下/确定"的任何操作冲突。
   注意 GPIO0 同时是 strapping 脚：上电瞬间按住会进下载模式，这是既有行为；
   运行期读电平没有副作用。 */
#define ABORT_PIN       0
#define ABORT_HOLD_MS   600     /* 600ms 才认，避免短按误触 */

static volatile bool s_abort_on = false;
static bool s_abort_task_ready = false;

static void abort_monitor(void *arg)
{
    (void)arg;
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << ABORT_PIN,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);

    int hold = 0;
    for (;;) {
        if (!s_abort_on) {
            hold = 0;
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        if (gpio_get_level(ABORT_PIN) == 0) {
            hold += 10;
            if (hold >= ABORT_HOLD_MS) {
                hold = 0;
                /* C 端长循环里解释器不跑，先把电机停掉再抛中断 */
                motor_apply(1, 0);
                motor_apply(2, 0);
                mp_sched_keyboard_interrupt();
            }
        } else {
            hold = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static mp_obj_t letu_abort(size_t n_args, const mp_obj_t *args)
{
    if (!s_abort_task_ready) {
        s_abort_task_ready = true;
        xTaskCreatePinnedToCore(abort_monitor, "letu_abort", 2048, NULL,
                                configMAX_PRIORITIES - 2, NULL, 0);
    }
    s_abort_on = (n_args > 0) && mp_obj_is_true(args[0]);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_abort_obj, 0, 1, letu_abort);

/* ---------------- 按键：左键 D48 / 右键 D46 ----------------
 * 与 menu.py 的 KEY_DN=48 / KEY_OK=46 一致（上拉，按下为低）。
 * 独立 5ms 轮询任务，只读电平：不打中断、不改电平，所以和菜单并行读同一
 * GPIO 不冲突；也不占 VM 主线程，学生程序里调用是纯查表，几个 us 返回。
 *
 * 事件语义：
 *   click   释放后 350ms 内没有第二击才置位 —— 双击时不会误报单击
 *   double  第二击按下时置位
 *   hold    按住满 600ms 立即置位（只报一次，其后的释放不再产生 click）
 */
#define KEY_L_PIN           48
#define KEY_R_PIN           46
#define KEY_PERIOD_MS       5
#define KEY_DEBOUNCE_TICKS  (20 / KEY_PERIOD_MS)   /* 20ms 去抖 */
#define KEY_HOLD_US         (600 * 1000)
#define KEY_DBL_US          (350 * 1000)

#define KEY_EV_CLICK        0x01
#define KEY_EV_DOUBLE       0x02
#define KEY_EV_HOLD         0x04
#define KEY_EV_ANY          0x07

typedef struct {
    int     pin;
    volatile uint8_t evt;      /* 待取事件位 */
    uint8_t dbc;               /* 去抖计数 */
    bool    raw;               /* 去抖后的稳定状态，true=按下 */
    bool    hold_fired;
    bool    click_pending;
    bool    arm_dbl;
    bool    is_second;         /* 本次按下是双击的第二击 */
    int64_t down_us;
    int64_t rel_us;
} letu_key_t;

static letu_key_t s_keys[2] = {
    { .pin = KEY_L_PIN },
    { .pin = KEY_R_PIN },
};
static bool s_key_ready = false;
static portMUX_TYPE s_key_mux = portMUX_INITIALIZER_UNLOCKED;

static void key_scan(int64_t now)
{
    for (int i = 0; i < 2; i++) {
        letu_key_t *k = &s_keys[i];
        bool down = (gpio_get_level((gpio_num_t)k->pin) == 0);

        if (down != k->raw) {
            if (++k->dbc >= KEY_DEBOUNCE_TICKS) {
                k->dbc = 0;
                k->raw = down;
                if (down) {
                    /* 按下沿 */
                    if (k->arm_dbl && (now - k->rel_us) <= KEY_DBL_US) {
                        taskENTER_CRITICAL(&s_key_mux);
                        k->evt |= KEY_EV_DOUBLE;
                        taskEXIT_CRITICAL(&s_key_mux);
                        k->arm_dbl = false;
                        k->click_pending = false;
                        k->is_second = true;
                    } else {
                        k->is_second = false;
                    }
                    k->down_us = now;
                    k->hold_fired = false;
                } else {
                    /* 释放沿 */
                    k->rel_us = now;
                    if (!k->hold_fired && !k->is_second) {
                        k->click_pending = true;
                        k->arm_dbl = true;
                    }
                    k->is_second = false;
                }
            }
        } else {
            k->dbc = 0;
        }

        if (k->raw) {
            if (!k->hold_fired && (now - k->down_us) >= KEY_HOLD_US) {
                taskENTER_CRITICAL(&s_key_mux);
                k->evt |= KEY_EV_HOLD;
                taskEXIT_CRITICAL(&s_key_mux);
                k->hold_fired = true;
                k->click_pending = false;
                k->arm_dbl = false;
            }
        } else if (k->click_pending && k->arm_dbl &&
                   (now - k->rel_us) >= KEY_DBL_US) {
            /* 双击窗口过去了，确认这是一次单击 */
            taskENTER_CRITICAL(&s_key_mux);
            k->evt |= KEY_EV_CLICK;
            taskEXIT_CRITICAL(&s_key_mux);
            k->click_pending = false;
            k->arm_dbl = false;
        }
    }
}

static void letu_key_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(KEY_PERIOD_MS) > 0
                              ? pdMS_TO_TICKS(KEY_PERIOD_MS) : 1;
    for (;;) {
        key_scan(esp_timer_get_time());
        vTaskDelayUntil(&last, period);
    }
}

static void key_init_once(void)
{
    if (s_key_ready) return;
    s_key_ready = true;

    gpio_config_t io = {
        .pin_bit_mask = (1ULL << KEY_L_PIN) | (1ULL << KEY_R_PIN),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);

    int64_t now = esp_timer_get_time();
    for (int i = 0; i < 2; i++) {
        bool down = (gpio_get_level((gpio_num_t)s_keys[i].pin) == 0);
        s_keys[i].evt = 0;
        s_keys[i].dbc = 0;
        s_keys[i].raw = down;
        s_keys[i].hold_fired = down;   /* 启动时就按着，不当作长按 */
        s_keys[i].click_pending = false;
        s_keys[i].arm_dbl = false;
        s_keys[i].is_second = false;
        s_keys[i].down_us = now;
        s_keys[i].rel_us = now;
    }
    xTaskCreatePinnedToCore(letu_key_task, "letu_key", 3072, NULL, 6, NULL, 0);
}

static int key_index_of(int pin)
{
    if (pin == KEY_L_PIN) return 0;
    if (pin == KEY_R_PIN) return 1;
    return -1;
}

static uint32_t key_kind_mask(mp_obj_t o)
{
    if (mp_obj_is_int(o)) return (uint32_t)mp_obj_get_int(o);
    if (mp_obj_is_str(o)) {
        const char *s = mp_obj_str_get_str(o);
        if (!strcmp(s, "click") || !strcmp(s, "single")) return KEY_EV_CLICK;
        if (!strcmp(s, "double")) return KEY_EV_DOUBLE;
        if (!strcmp(s, "hold") || !strcmp(s, "long"))   return KEY_EV_HOLD;
        if (!strcmp(s, "any"))   return KEY_EV_ANY;
    }
    return 0;
}

/* letu.key(pin, kind) -> bool
 * pin : 48=左键 / 46=右键
 * kind: "click" / "double" / "hold"（缺省=任意事件）
 * 读到就消费掉，不会重复触发。 */
static mp_obj_t letu_key(size_t n_args, const mp_obj_t *args)
{
    key_init_once();
    int i = key_index_of((int)mp_obj_get_int(args[0]));
    if (i < 0) return mp_const_false;

    uint32_t mask = (n_args >= 2) ? key_kind_mask(args[1]) : KEY_EV_ANY;
    if (!mask) return mp_const_false;

    uint8_t got;
    taskENTER_CRITICAL(&s_key_mux);
    got = (uint8_t)(s_keys[i].evt & mask);
    if (got) s_keys[i].evt &= (uint8_t)~mask;
    taskEXIT_CRITICAL(&s_key_mux);
    return mp_obj_new_bool(got != 0);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_key_obj, 1, 2, letu_key);

/* letu.key_reset() 清掉残留事件，程序开头调一次，避免把菜单里按的键带进来 */
static mp_obj_t letu_key_reset(void)
{
    key_init_once();
    taskENTER_CRITICAL(&s_key_mux);
    for (int i = 0; i < 2; i++) {
        s_keys[i].evt = 0;
        s_keys[i].click_pending = false;
        s_keys[i].arm_dbl = false;
        s_keys[i].is_second = false;
        s_keys[i].hold_fired = s_keys[i].raw;
        s_keys[i].down_us = esp_timer_get_time();
    }
    taskEXIT_CRITICAL(&s_key_mux);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(letu_key_reset_obj, letu_key_reset);

/* letu.key_level(pin) -> 0/1，原始电平，调线时用 */
/* ---------------- 超声波（HC-SR04 兼容，Trig/Echo 双引脚） ----------------
 * 原来的计数逻辑住在 Python 的 encoder.py，生成一堆辅助代码；
 * 这里改成固件里的两个函数，积木只输出一行调用：
 *   letu.sonar(trig, echo)                        -> 距离 cm（超时 -1.0）
 *   letu.sonar_cnt(trig, echo, th, ms)            -> 配置并清零，返回 0
 *   letu.sonar_cnt(0, 0, 0, 0)                    -> 测一次并返回累计计数
 */
static int s_us_trig = -1;
static int s_us_echo = -1;
static float s_us_th = 20.0f;
static int s_us_interval = 0;
static int s_us_count = 0;
static bool s_us_active = false;
static int64_t s_us_last_seen = 0;
static int64_t s_us_last_cnt = 0;

/* GPIO39~42 在 ESP32-S3 上默认是 JTAG（MTCK/MTDO/MTDI/MTMS），上电时 IO_MUX
 * 还挂着 JTAG 功能，只调 gpio_set_direction 改的是 GPIO 矩阵那一边，实际读不到
 * 外部电平。必须走 gpio_config 把 IO_MUX 一起切回 GPIO 功能。 */
static void us_prepare(int trig, int echo)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << trig) | (1ULL << echo),
        .mode         = GPIO_MODE_INPUT_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,   /* 和 Arduino 的 pinMode 一样浮空 */
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    gpio_set_direction((gpio_num_t)trig, GPIO_MODE_OUTPUT);
    gpio_set_direction((gpio_num_t)echo, GPIO_MODE_INPUT);
    gpio_set_level((gpio_num_t)trig, 0);
    esp_rom_delay_us(50);
}

static float us_measure_cm(int trig, int echo)
{
    if (trig <= 0 || echo <= 0 || trig == echo) return -1.0f;

    us_prepare(trig, echo);

    for (int attempt = 0; attempt < 2; attempt++) {
        /* 上一次的回波还没结束（模块没接好会一直是高），先等它落下来 */
        int64_t w0 = esp_timer_get_time();
        while (gpio_get_level((gpio_num_t)echo) == 1) {
            if (esp_timer_get_time() - w0 > 8000) break;
        }
        esp_rom_delay_us(5);

        /* Trig 触发：拉低 2us，保持高 10us，再拉低 */
        gpio_set_level((gpio_num_t)trig, 0);
        esp_rom_delay_us(2);
        gpio_set_level((gpio_num_t)trig, 1);
        esp_rom_delay_us(10);
        gpio_set_level((gpio_num_t)trig, 0);

        int64_t t0 = esp_timer_get_time();
        int64_t t_up = 0, t_dn = 0;
        while (esp_timer_get_time() - t0 < 30000) {       /* 30ms 内等上升沿 */
            if (gpio_get_level((gpio_num_t)echo) == 1) { t_up = esp_timer_get_time(); break; }
        }
        if (t_up) {
            while (esp_timer_get_time() - t_up < 40000) { /* 高电平最长 40ms（约 686cm） */
                if (gpio_get_level((gpio_num_t)echo) == 0) { t_dn = esp_timer_get_time(); break; }
            }
            if (t_dn > t_up) {
                float cm = (float)(t_dn - t_up) / 58.0f;
                if (cm >= 0.5f) return cm;
            }
        }
        esp_rom_delay_us(20000);                          /* 失败等 20ms 再试一次 */
    }
    return -1.0f;
}

static mp_obj_t letu_sonar(size_t n_args, const mp_obj_t *args)
{
    (void)n_args;
    float cm = us_measure_cm((int)mp_obj_get_int(args[0]),
                             (int)mp_obj_get_int(args[1]));
    return mp_obj_new_float(cm);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_sonar_obj, 2, 2, letu_sonar);

static mp_obj_t letu_sonar_cnt(size_t n_args, const mp_obj_t *args)
{
    int trig = (n_args > 0) ? (int)mp_obj_get_int(args[0]) : 0;
    int echo = (n_args > 1) ? (int)mp_obj_get_int(args[1]) : 0;

    if (trig > 0 && echo > 0) {
        s_us_trig = trig;
        s_us_echo = echo;
        if (n_args > 2) {
            float th = (float)mp_obj_get_float(args[2]);
            if (th > 0) s_us_th = th;
        }
        s_us_interval = (n_args > 3) ? (int)mp_obj_get_int(args[3]) : 0;
        s_us_count = 0;
        s_us_active = false;
        s_us_last_seen = 0;
        s_us_last_cnt = 0;
        us_prepare(trig, echo);
        return mp_obj_new_int(0);
    }
    if (s_us_trig <= 0 || s_us_echo <= 0) return mp_obj_new_int(0);

    float cm = us_measure_cm(s_us_trig, s_us_echo);
    if (cm < 0) cm = 180.0f;          /* 超时按最远处理 */

    int64_t now = esp_timer_get_time() / 1000;
    if (cm < s_us_th) {
        if (!s_us_active) {
            bool ok = (s_us_interval == 0) || (s_us_last_cnt == 0) ||
                      ((now - s_us_last_cnt) >= s_us_interval);
            if (ok) {
                s_us_count++;
                s_us_last_cnt = now;
            }
            s_us_active = true;
        }
        s_us_last_seen = now;
    } else if (s_us_active && (now - s_us_last_seen) > 50) {
        s_us_active = false;          /* 连续 50ms 看不到才认为离开 */
        s_us_last_seen = 0;
    }
    return mp_obj_new_int(s_us_count);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_sonar_cnt_obj, 0, 4, letu_sonar_cnt);

static mp_obj_t letu_key_level(mp_obj_t pin_in)
{
    key_init_once();
    return mp_obj_new_int(gpio_get_level((gpio_num_t)mp_obj_get_int(pin_in)));
}
static MP_DEFINE_CONST_FUN_OBJ_1(letu_key_level_obj, letu_key_level);

/* ---------------- 模块表 ---------------- */
static const mp_rom_map_elem_t letu_globals[] = {
    { MP_ROM_QSTR(MP_QSTR___name__), MP_ROM_QSTR(MP_QSTR_letu) },
    { MP_ROM_QSTR(MP_QSTR_blink),    MP_ROM_PTR(&letu_blink_obj) },
    { MP_ROM_QSTR(MP_QSTR_motor),    MP_ROM_PTR(&letu_motor_obj) },
    { MP_ROM_QSTR(MP_QSTR_run12),    MP_ROM_PTR(&letu_run12_obj) },
    { MP_ROM_QSTR(MP_QSTR_stop),     MP_ROM_PTR(&letu_stop_obj) },
    { MP_ROM_QSTR(MP_QSTR_dir),      MP_ROM_PTR(&letu_dir_obj) },
    { MP_ROM_QSTR(MP_QSTR_four_wheel), MP_ROM_PTR(&letu_four_wheel_obj) },
    { MP_ROM_QSTR(MP_QSTR_abort),    MP_ROM_PTR(&letu_abort_obj) },
    { MP_ROM_QSTR(MP_QSTR_pwminfo),  MP_ROM_PTR(&letu_pwminfo_obj) },

    { MP_ROM_QSTR(MP_QSTR_enc),         MP_ROM_PTR(&letu_enc_obj) },
    { MP_ROM_QSTR(MP_QSTR_enc4),        MP_ROM_PTR(&letu_enc4_obj) },
    { MP_ROM_QSTR(MP_QSTR_enc_raw),     MP_ROM_PTR(&letu_enc_raw_obj) },
    { MP_ROM_QSTR(MP_QSTR_enc_version), MP_ROM_PTR(&letu_enc_version_obj) },
    { MP_ROM_QSTR(MP_QSTR_enc_reset),   MP_ROM_PTR(&letu_enc_reset_obj) },
    { MP_ROM_QSTR(MP_QSTR_enc_sign),    MP_ROM_PTR(&letu_enc_sign_obj) },
    { MP_ROM_QSTR(MP_QSTR_encdbg),      MP_ROM_PTR(&letu_encdbg_obj) },
    { MP_ROM_QSTR(MP_QSTR_enc_shadow),  MP_ROM_PTR(&letu_enc_shadow_obj) },
    { MP_ROM_QSTR(MP_QSTR_enc_shadow4), MP_ROM_PTR(&letu_enc_shadow4_obj) },
    { MP_ROM_QSTR(MP_QSTR_encinfo),     MP_ROM_PTR(&letu_encinfo_obj) },

    { MP_ROM_QSTR(MP_QSTR_adc),         MP_ROM_PTR(&letu_adc_obj) },
    { MP_ROM_QSTR(MP_QSTR_adc_err),     MP_ROM_PTR(&letu_adc_err_obj) },
    { MP_ROM_QSTR(MP_QSTR_light),       MP_ROM_PTR(&letu_light_obj) },
    { MP_ROM_QSTR(MP_QSTR_light4),      MP_ROM_PTR(&letu_light4_obj) },
    { MP_ROM_QSTR(MP_QSTR_light_raw),    MP_ROM_PTR(&letu_light_raw_obj) },
    { MP_ROM_QSTR(MP_QSTR_light_filter), MP_ROM_PTR(&letu_light_filter_obj) },
    { MP_ROM_QSTR(MP_QSTR_light_calib),   MP_ROM_PTR(&letu_light_calib_obj) },
    { MP_ROM_QSTR(MP_QSTR_line_mode),     MP_ROM_PTR(&letu_line_mode_obj) },
    { MP_ROM_QSTR(MP_QSTR_line_four_junction), MP_ROM_PTR(&letu_line_four_junction_obj) },
    { MP_ROM_QSTR(MP_QSTR_align_to_line),     MP_ROM_PTR(&letu_align_to_line_obj) },
    { MP_ROM_QSTR(MP_QSTR_align_vertical_line), MP_ROM_PTR(&letu_align_vertical_line_obj) },
    { MP_ROM_QSTR(MP_QSTR_turn_stop_at_line), MP_ROM_PTR(&letu_turn_stop_at_line_obj) },
    { MP_ROM_QSTR(MP_QSTR_turn_in_place),     MP_ROM_PTR(&letu_turn_in_place_obj) },
    { MP_ROM_QSTR(MP_QSTR_rotate_by_seeline), MP_ROM_PTR(&letu_rotate_by_seeline_obj) },
    { MP_ROM_QSTR(MP_QSTR_line_one_yuzhi),    MP_ROM_PTR(&letu_line_one_yuzhi_obj) },
    { MP_ROM_QSTR(MP_QSTR_line_one_time),     MP_ROM_PTR(&letu_line_one_time_obj) },
    { MP_ROM_QSTR(MP_QSTR_line_two_junction), MP_ROM_PTR(&letu_line_two_junction_obj) },
    { MP_ROM_QSTR(MP_QSTR_line_two_time),     MP_ROM_PTR(&letu_line_two_time_obj) },
    { MP_ROM_QSTR(MP_QSTR_line_four_time),    MP_ROM_PTR(&letu_line_four_time_obj) },
    { MP_ROM_QSTR(MP_QSTR_line_four_rodecome), MP_ROM_PTR(&letu_line_four_rodecome_obj) },
    { MP_ROM_QSTR(MP_QSTR_drive_straight),    MP_ROM_PTR(&letu_drive_straight_obj) },
    { MP_ROM_QSTR(MP_QSTR_encoder_brake),     MP_ROM_PTR(&letu_encoder_brake_obj) },
    { MP_ROM_QSTR(MP_QSTR_enc_motor_count),   MP_ROM_PTR(&letu_enc_motor_count_obj) },
    { MP_ROM_QSTR(MP_QSTR_enc_turn_angle),    MP_ROM_PTR(&letu_enc_turn_angle_obj) },
    { MP_ROM_QSTR(MP_QSTR_enc_line_junction), MP_ROM_PTR(&letu_enc_line_junction_obj) },
    { MP_ROM_QSTR(MP_QSTR_enc_straight_step), MP_ROM_PTR(&letu_enc_straight_step_obj) },
    { MP_ROM_QSTR(MP_QSTR_enc_two_line),      MP_ROM_PTR(&letu_enc_two_line_obj) },
    { MP_ROM_QSTR(MP_QSTR_gyro_turn),         MP_ROM_PTR(&letu_gyro_turn_obj) },
    { MP_ROM_QSTR(MP_QSTR_gyro_turn_wheel),   MP_ROM_PTR(&letu_gyro_turn_wheel_obj) },
    { MP_ROM_QSTR(MP_QSTR_gyro_straight),     MP_ROM_PTR(&letu_gyro_straight_obj) },
    { MP_ROM_QSTR(MP_QSTR_gyro_straight_until), MP_ROM_PTR(&letu_gyro_straight_until_obj) },
    { MP_ROM_QSTR(MP_QSTR_imu_straight),      MP_ROM_PTR(&letu_imu_straight_obj) },
    { MP_ROM_QSTR(MP_QSTR_imu_reset),         MP_ROM_PTR(&letu_imu_reset_obj) },
    { MP_ROM_QSTR(MP_QSTR_two_wheel_orbit),   MP_ROM_PTR(&letu_two_wheel_orbit_obj) },
    { MP_ROM_QSTR(MP_QSTR_dead),              MP_ROM_PTR(&letu_dead_obj) },

    { MP_ROM_QSTR(MP_QSTR_gyro_init),    MP_ROM_PTR(&letu_gyro_init_obj) },
    { MP_ROM_QSTR(MP_QSTR_gyro_info),    MP_ROM_PTR(&letu_gyro_info_obj) },
    { MP_ROM_QSTR(MP_QSTR_yaw),          MP_ROM_PTR(&letu_yaw_obj) },
    { MP_ROM_QSTR(MP_QSTR_yaw_reset),    MP_ROM_PTR(&letu_yaw_reset_obj) },
    { MP_ROM_QSTR(MP_QSTR_gyro_z),       MP_ROM_PTR(&letu_gyro_z_obj) },
    { MP_ROM_QSTR(MP_QSTR_gyro_xyz),     MP_ROM_PTR(&letu_gyro_xyz_obj) },
    { MP_ROM_QSTR(MP_QSTR_acc),          MP_ROM_PTR(&letu_acc_obj) },
    { MP_ROM_QSTR(MP_QSTR_temp),         MP_ROM_PTR(&letu_temp_obj) },
    { MP_ROM_QSTR(MP_QSTR_gyro_invert),  MP_ROM_PTR(&letu_gyro_invert_obj) },
    { MP_ROM_QSTR(MP_QSTR_auto_bias),    MP_ROM_PTR(&letu_auto_bias_obj) },
    { MP_ROM_QSTR(MP_QSTR_gyro_dlpf),    MP_ROM_PTR(&letu_gyro_dlpf_obj) },
    { MP_ROM_QSTR(MP_QSTR_gyro_bias),    MP_ROM_PTR(&letu_gyro_bias_obj) },
    { MP_ROM_QSTR(MP_QSTR_gyro_bias_update), MP_ROM_PTR(&letu_gyro_bias_update_obj) },

    { MP_ROM_QSTR(MP_QSTR_sonar),        MP_ROM_PTR(&letu_sonar_obj) },
    { MP_ROM_QSTR(MP_QSTR_sonar_cnt),    MP_ROM_PTR(&letu_sonar_cnt_obj) },

    { MP_ROM_QSTR(MP_QSTR_beep),        MP_ROM_PTR(&letu_beep_obj) },
    { MP_ROM_QSTR(MP_QSTR_selftest),    MP_ROM_PTR(&letu_selftest_obj) },
    { MP_ROM_QSTR(MP_QSTR_task_stats),  MP_ROM_PTR(&letu_task_stats_obj) },
    { MP_ROM_QSTR(MP_QSTR_tick_hz),     MP_ROM_PTR(&letu_tick_hz_obj) },
    { MP_ROM_QSTR(MP_QSTR_i2c_probe),   MP_ROM_PTR(&letu_i2c_probe_obj) },

    { MP_ROM_QSTR(MP_QSTR_key),         MP_ROM_PTR(&letu_key_obj) },
    { MP_ROM_QSTR(MP_QSTR_key_reset),   MP_ROM_PTR(&letu_key_reset_obj) },
    { MP_ROM_QSTR(MP_QSTR_key_level),   MP_ROM_PTR(&letu_key_level_obj) },

    { MP_ROM_QSTR(MP_QSTR_ENC_PPR),     MP_ROM_INT(1040) },    { MP_ROM_QSTR(MP_QSTR_SENSOR_MS),   MP_ROM_INT(SENSOR_PERIOD_MS) },
    { MP_ROM_QSTR(MP_QSTR_M1),       MP_ROM_INT(1) },
    { MP_ROM_QSTR(MP_QSTR_M2),       MP_ROM_INT(2) },
    { MP_ROM_QSTR(MP_QSTR_M3),       MP_ROM_INT(3) },
    { MP_ROM_QSTR(MP_QSTR_M4),       MP_ROM_INT(4) },
};
static MP_DEFINE_CONST_DICT(letu_dict, letu_globals);

const mp_obj_module_t mp_module_letu = {
    .base    = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&letu_dict,
};

MP_REGISTER_MODULE(MP_QSTR_letu, mp_module_letu);
