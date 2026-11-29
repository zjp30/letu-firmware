// usermod/letu/mod_letu.c —— 阶段A 固件里的最小 letu 模块
// 只做三件事：闪灯、单路电机、双路电机。全部自包含（不依赖 letu_motor 组件），
// 目的是先把「烧固件 → import letu → 轮子转」这条链路立起来。
#include "py/runtime.h"
#include "py/obj.h"
#include "py/mpstate.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/pcnt.h"
#include "esp_attr.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* ---------------- 板级参数（和 letu_board.h 保持一致） ---------------- */
#define PWM_FREQ_HZ     1000        // 与 Arduino analogWrite 默认一致
#define PWM_BITS        LEDC_TIMER_8_BIT
#define PWM_MAX         255

static const int M_IN1[4] = {5, 7, 21, 11};
static const int M_IN2[4] = {6, 38, 10, 12};
static bool  s_dir[4]  = {true, true, true, true};
static int8_t s_ch[4][2] = {{-1, -1}, {-1, -1}, {-1, -1}, {-1, -1}};
static int s_dbg[6] = {0, 0, 0, 0, 0, 0};   /* 调试：0=timer 返回值 1=首通道 2=末通道 3/4=ch0/ch1 当前 duty */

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

/* ---------------- letu.motor(no, speed)  1..4, -100..100 ---------------- */
static void motor_apply(int no, int speed)
{
    if (no < 1 || no > 4) return;
    if (speed > 100) speed = 100;
    if (speed < -100) speed = -100;

    const int idx = no - 1;
    const int pwm = (speed < 0 ? -speed : speed) * PWM_MAX / 100;
    const bool fwd = s_dir[idx] ^ (speed > 0);

    if (speed == 0) {                       // 与原版一致：两路全高 = 刹车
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

static mp_obj_t letu_motor(mp_obj_t no_in, mp_obj_t spd_in)
{
    pwm_init_once();
    motor_apply((int)mp_obj_get_int(no_in), (int)mp_obj_get_int(spd_in));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(letu_motor_obj, letu_motor);

/* letu.pwminfo() -> (timer_err, ch0_err, ch7_err, duty_ch0, duty_ch1)  现场排障用 */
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

/* ---------------- letu.run12(l, r) ---------------- */
static mp_obj_t letu_run12(mp_obj_t l_in, mp_obj_t r_in)
{
    pwm_init_once();
    motor_apply(1, (int)mp_obj_get_int(l_in));
    motor_apply(2, (int)mp_obj_get_int(r_in));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(letu_run12_obj, letu_run12);

/* ---------------- letu.stop()  四路占空比清零 ---------------- */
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

/* ---------------- letu.dir(no, forward) ---------------- */
static mp_obj_t letu_dir(mp_obj_t no_in, mp_obj_t fwd_in)
{
    int no = (int)mp_obj_get_int(no_in);
    if (no < 1 || no > 4) mp_raise_ValueError(MP_ERROR_TEXT("motor 1..4"));
    s_dir[no - 1] = mp_obj_get_int(fwd_in) != 0;
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(letu_dir_obj, letu_dir);

/* ---------------- letu.blink(pin, count, period_ms) ---------------- */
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

/* ---------------- 编码器：GPIO 双边沿中断做 4 倍频正交解码 ----------------
 * Arduino 侧 LetuEncoder 用 ESP32Encoder（x4 计数，1040 计数/圈），引脚
 * {13,14}{15,16}{36,35}{40,39}，且 encoderSwapAB = {1 真, 2 假, 3 真, 4 假}。
 * 这里不引 PCNT，直接用 GPIO ISR 自己数：A/B 两相都挂 ANYEDGE，
 * 每次边沿读两相电平，a==b 说明正转，否则反转（标准 4 倍频）。
 * 好处：只依赖 driver/gpio（已经在用），不引入额外 IDF 组件。
 */
#define ENC_N       4
#define ENC_SWAP3   1               /* 1/3 号编码器 A/B 互换，和原库一致 */

static const int ENC_A[4] = {13, 15, 36, 40};
static const int ENC_B[4] = {14, 16, 35, 39};

static volatile int32_t s_enc[4] = {0, 0, 0, 0};
static int8_t s_enc_sign[4] = {1, 1, 1, 1};   /* 实测：四路“电机正转”都得到正计数，默认全 +1，可运行时用 enc_sign() 纠正 */
static bool s_enc_ready = false;
static int s_enc_dbg[3] = {0, 0, 0};   /* 0=install 返回码 1=A 通道 add 返回码 2=B 通道 add 返回码 */
static volatile int32_t s_hits[8] = {0, 0, 0, 0, 0, 0, 0, 0};   /* 每个针脚的中断命中次数 */
static int s_add_err[8] = {0, 0, 0, 0, 0, 0, 0, 0};             /* 每个针脚的 add 返回码 */
static volatile uint8_t s_prev[4] = {0, 0, 0, 0};               /* 每个通道上一次的 (A<<1)|B 状态 */

/* ---------------- PCNT 硬件正交解码（首选方案，和 Arduino attachFullQuad 等价） ----------------
 * 用法和原 Arduino 的 ESP32Encoder 完全一致：legacy driver/pcnt.h + H_LIM/L_LIM 溢出中断。
 * 每单元两个通道：A 边沿 + B 电平、B 边沿 + A 电平 → 硬件四倍频。
 * 硬件在到达 ±32767 时不会自动回绕，必须靠中断把整段限值加进软件累加器并清零，
 * 这样读多读少都不会丢数（这正是原库 esp32encoder_pcnt_intr_handler 的做法）。
 */
static int s_pcnt_err[4] = {0x7fffffff, 0x7fffffff, 0x7fffffff, 0x7fffffff};
static bool s_pcnt_ok = false;
static volatile int64_t s_pcnt_base[4] = {0, 0, 0, 0};   /* 溢出中断累加值 */
#define PCNT_H_LIM_V  32767
#define PCNT_L_LIM_V  (-32768)

static void IRAM_ATTR letu_pcnt_isr(void *arg)
{
    int idx = (int)(intptr_t)arg;
    uint32_t st = 0;
    if (pcnt_get_event_status((pcnt_unit_t)idx, &st) != ESP_OK) return;
    if (st & ((uint32_t)1 << PCNT_EVT_H_LIM)) {
        s_pcnt_base[idx] += PCNT_H_LIM_V;
        pcnt_counter_clear((pcnt_unit_t)idx);
    } else if (st & ((uint32_t)1 << PCNT_EVT_L_LIM)) {
        s_pcnt_base[idx] += PCNT_L_LIM_V;
        pcnt_counter_clear((pcnt_unit_t)idx);
    }
}

static bool pcnt_setup(void)
{
    pcnt_isr_service_install(0);   /* 已装过返回 ESP_ERR_INVALID_STATE，忽略 */

    for (int i = 0; i < ENC_N; i++) {
        pcnt_unit_t u = (pcnt_unit_t)i;
        /* 内部上拉，和原库 useInternalWeakPullResistors = up 一致 */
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

        /* 1us 级毛刺滤波（APB 80MHz，100 个周期 ≈ 1.25us） */
        pcnt_set_filter_value(u, 100);
        pcnt_filter_enable(u);

        pcnt_event_enable(u, PCNT_EVT_H_LIM);
        pcnt_event_enable(u, PCNT_EVT_L_LIM);
        esp_err_t e_isr = pcnt_isr_handler_add(u, letu_pcnt_isr, (void *)(intptr_t)i);
        if (e_isr != ESP_OK) {
            s_pcnt_err[i] = (int)e_isr;
            return false;
        }

        pcnt_counter_pause(u);
        pcnt_counter_clear(u);
        pcnt_counter_resume(u);
        s_pcnt_err[i] = 0;
        s_pcnt_base[i] = 0;
    }
    return true;
}

/* 读：中断累加值 + 当前 16 位计数器 */
static int64_t pcnt_read(int idx)
{
    int16_t v = 0;
    pcnt_get_counter_value((pcnt_unit_t)idx, &v);
    return s_pcnt_base[idx] + (int64_t)v;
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
    int slot = (int)(intptr_t)arg;          /* slot = 通道 * 2 + 相位(0=A,1=B) */
    int idx = slot >> 1;
    s_hits[slot]++;
    uint8_t now = (uint8_t)((gpio_get_level(ENC_A[idx]) << 1) | gpio_get_level(ENC_B[idx]));
    uint8_t prev = s_prev[idx];
    if (now != prev) {
        s_enc[idx] += QDEC[(prev << 2) | now] * s_enc_sign[idx];
        s_prev[idx] = now;
    }
}

static void enc_init_once(void)
{
    if (s_enc_ready) return;
    s_enc_ready = true;

    /* 首选 PCNT 硬件正交解码 */
    if (pcnt_setup()) {
        s_pcnt_ok = true;
        return;
    }

    /* 回退：GPIO 双边沿 + 状态表解码 */
    s_enc_dbg[0] = (int)gpio_install_isr_service(0);   /* 已经装过会返回 ESP_ERR_INVALID_STATE，忽略 */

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

/* ---------------- 自检：把某个空闲引脚做成输出自己翻转，用同一套 GPIO ISR 数边沿 ----------------
 * letu.selftest(pin=45, n=100) -> (install_err, add_err, isr_cnt)，期望 isr_cnt == 2*n
 */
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

/* letu.encdbg() -> (install_err, addA_err, addB_err) */
static mp_obj_t letu_encdbg(void)
{
    enc_init_once();
    mp_obj_t r[3] = {
        mp_obj_new_int(s_enc_dbg[0]), mp_obj_new_int(s_enc_dbg[1]), mp_obj_new_int(s_enc_dbg[2]),
    };
    return mp_obj_new_tuple(3, r);
}
static MP_DEFINE_CONST_FUN_OBJ_0(letu_encdbg_obj, letu_encdbg);

/* letu.enc(no) -> 累计计数（1..4，可正可负） */
static mp_obj_t letu_enc(mp_obj_t no_in)
{
    int no = (int)mp_obj_get_int(no_in);
    if (no < 1 || no > ENC_N) mp_raise_ValueError(MP_ERROR_TEXT("enc 1..4"));
    enc_init_once();
    int32_t v;
    if (s_pcnt_ok) {
        v = (int32_t)pcnt_read(no - 1);
    } else {
        v = s_enc[no - 1];
    }
    return mp_obj_new_int((mp_int_t)(v * s_enc_sign[no - 1]));
}
static MP_DEFINE_CONST_FUN_OBJ_1(letu_enc_obj, letu_enc);

/* letu.enc_raw(no) -> 未做方向校正的原始计数 */
static mp_obj_t letu_enc_raw(mp_obj_t no_in)
{
    int no = (int)mp_obj_get_int(no_in);
    if (no < 1 || no > ENC_N) mp_raise_ValueError(MP_ERROR_TEXT("enc 1..4"));
    enc_init_once();
    int32_t v;
    if (s_pcnt_ok) {
        v = (int32_t)pcnt_read(no - 1);
    } else {
        v = s_enc[no - 1];
    }
    return mp_obj_new_int((mp_int_t)v);
}
static MP_DEFINE_CONST_FUN_OBJ_1(letu_enc_raw_obj, letu_enc_raw);

/* letu.enc_version() -> 'pcnt' 或 'isr' */
static mp_obj_t letu_enc_version(void)
{
    enc_init_once();
    return mp_obj_new_str(s_pcnt_ok ? "pcnt" : "isr", s_pcnt_ok ? 4 : 3);
}
static MP_DEFINE_CONST_FUN_OBJ_0(letu_enc_version_obj, letu_enc_version);

/* letu.enc_reset() 全部清零；letu.enc_reset(n) 只清某一个 */
static mp_obj_t letu_enc_reset(size_t n_args, const mp_obj_t *args)
{
    enc_init_once();
    if (n_args == 0) {
        for (int i = 0; i < ENC_N; i++) {
            s_enc[i] = 0;
            if (s_pcnt_ok) {
                pcnt_counter_pause((pcnt_unit_t)i);
                pcnt_counter_clear((pcnt_unit_t)i);
                s_pcnt_base[i] = 0;
                pcnt_counter_resume((pcnt_unit_t)i);
            }
        }
    } else {
        int no = (int)mp_obj_get_int(args[0]);
        if (no < 1 || no > ENC_N) mp_raise_ValueError(MP_ERROR_TEXT("enc 1..4"));
        s_enc[no - 1] = 0;
        if (s_pcnt_ok) {
            pcnt_counter_pause((pcnt_unit_t)(no - 1));
            pcnt_counter_clear((pcnt_unit_t)(no - 1));
            s_pcnt_base[no - 1] = 0;
            pcnt_counter_resume((pcnt_unit_t)(no - 1));
        }
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_enc_reset_obj, 0, 1, letu_enc_reset);

/* letu.enc_sign(no, s)：s=1 保持，s=-1 计数取反，用来现场纠正转向 */
static mp_obj_t letu_enc_sign_set(mp_obj_t no_in, mp_obj_t s_in)
{
    int no = (int)mp_obj_get_int(no_in);
    if (no < 1 || no > ENC_N) mp_raise_ValueError(MP_ERROR_TEXT("enc 1..4"));
    s_enc_sign[no - 1] = mp_obj_get_int(s_in) < 0 ? -1 : 1;
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(letu_enc_sign_obj, letu_enc_sign_set);

/* ---------------- 光电传感器 ADC（对应 LetuMotorRun::GetLightVal / GetLightVal_B） ----------------
 * A 组 GPIO1/2/3/4 = ADC1_CH0..3；B 组 GPIO17/18/19/20 = ADC2_CH6..9。
 * ADC2 与 WiFi 共用，adc_oneshot 驱动内部走 esp_adc 仲裁，在这里直接读即可。
 * 输出就是原库 GetLightVal 里的“加权滤波后的原始值”（未做 0..100 归一化，
 * 归一化要用 EEPROM 里的黑白标定，交给 Python 层做，保持和原库一样的口径）。
 */
#include "esp_adc/adc_oneshot.h"

static adc_oneshot_unit_handle_t s_adc1 = NULL;
static adc_oneshot_unit_handle_t s_adc2 = NULL;
static int s_adc_err[2] = {0x7fffffff, 0x7fffffff};
static int s_adc_cfg[2][10];      /* 通道是否已经配置过 */
static bool s_adc_ready = false;

static const int SENSOR_PIN_A[4] = {1, 2, 3, 4};
static const int SENSOR_PIN_B[4] = {17, 18, 19, 20};

/* 引脚 -> (unit, channel)：S3 上 ADC1 是 GPIO1..10 -> CH0..9，ADC2 是 GPIO11..20 -> CH0..9 */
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
}

/* 单次原始采样，失败返回 -1 */
static int adc_raw(int group, int id)
{
    adc_init_once();
    adc_unit_t unit;
    adc_channel_t ch;
    if (!sensor_map(group, id, &unit, &ch)) return -1;
    adc_oneshot_unit_handle_t h = (unit == ADC_UNIT_1) ? s_adc1 : s_adc2;
    if (h == NULL) return -1;

    int u = (unit == ADC_UNIT_1) ? 0 : 1;
    int c = (int)ch;
    if (c < 0 || c > 9) return -1;
    if (!s_adc_cfg[u][c]) {
        adc_oneshot_chan_cfg_t cc = {
            .atten    = ADC_ATTEN_DB_12,
            .bitwidth = ADC_BITWIDTH_12,
        };
        if (adc_oneshot_config_channel(h, ch, &cc) != ESP_OK) return -1;
        s_adc_cfg[u][c] = 1;
    }
    int raw = 0;
    if (adc_oneshot_read(h, ch, &raw) != ESP_OK) return -1;
    return raw;
}

/* letu.adc(id, [group]) -> 原库 GetLightVal 的加权值（11 次采样，排序后取中间 5 个按 0.1/0.2/0.4/0.2/0.1 加权）
 * group 0=A 组（默认），1=B 组；id 0..3
 */
static mp_obj_t letu_adc(size_t n_args, const mp_obj_t *args)
{
    if (n_args < 1) mp_raise_ValueError(MP_ERROR_TEXT("adc(id, group=0)"));
    int id = (int)mp_obj_get_int(args[0]);
    int group = (n_args > 1) ? (int)mp_obj_get_int(args[1]) : 0;
    if (id < 0 || id > 3) mp_raise_ValueError(MP_ERROR_TEXT("id 0..3"));

    int vals[11];
    for (int i = 0; i < 11; i++) {
        int v = adc_raw(group, id);
        if (v < 0) return mp_obj_new_int(-1);
        vals[i] = v;
    }
    /* 冒泡排序（11 个元素，和原库一致） */
    for (int i = 0; i < 10; i++)
        for (int j = 0; j < 10 - i; j++)
            if (vals[j] > vals[j + 1]) { int t = vals[j]; vals[j] = vals[j + 1]; vals[j + 1] = t; }

    const float w[5] = {0.1f, 0.2f, 0.4f, 0.2f, 0.1f};
    float acc = 0.0f;
    for (int i = 0; i < 5; i++) acc += (float)vals[3 + i] * w[i];
    return mp_obj_new_int((mp_int_t)(acc + 0.5f));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_adc_obj, 1, 2, letu_adc);

/* letu.adc_err() -> (adc1_err, adc2_err) */
static mp_obj_t letu_adc_err(void)
{
    adc_init_once();
    mp_obj_t r[2] = { mp_obj_new_int(s_adc_err[0]), mp_obj_new_int(s_adc_err[1]) };
    return mp_obj_new_tuple(2, r);
}
static MP_DEFINE_CONST_FUN_OBJ_0(letu_adc_err_obj, letu_adc_err);

/* ---------------- 蜂鸣器（对应 LetuMotorRun::MC_SPEAKER，2700Hz 方波） ----------------
 * 不用 LEDC（会和电机 PWM 抢通道 0），纯 GPIO 翻转。
 * letu.beep([ms=100, times=1, freq=2700])
 */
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

    uint32_t half = (uint32_t)(500000 / freq);   /* us */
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

/* ---------------- 长按 D46 中断运行中的 Python 任务 ----------------
 * 纯 Python 打不断正在跑的循环（Pin.irq 里 raise、micropython.schedule 里 raise
 * 都只是打印异常，循环照跑），正确入口是 mp_sched_keyboard_interrupt()：
 * 它给解释器置一个 pending exception，解释器在下一条字节码抛 KeyboardInterrupt，
 * 任务里的 try/except 就能接住，不用复位、不掉蓝牙。
 *
 * 这里用一个优先级很高的 FreeRTOS 任务（每 10ms 让出 CPU，几乎不吃资源）盯 GPIO46，
 * 按住满 450ms 就触发一次中断。开关由 Python 侧 letu.abort(True/False) 控制，
 * 只在实际“运行任务”期间打开。
 */
#define ABORT_PIN       46
#define ABORT_HOLD_MS   450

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
                mp_sched_keyboard_interrupt();
            }
        } else {
            hold = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/* letu.abort() / letu.abort(True) / letu.abort(False) */
static mp_obj_t letu_abort(size_t n_args, const mp_obj_t *args)
{
    if (!s_abort_task_ready) {
        s_abort_task_ready = true;
        xTaskCreate(abort_monitor, "letu_abort", 2048, NULL,
                    configMAX_PRIORITIES - 2, NULL);
    }
    s_abort_on = (n_args > 0) && mp_obj_is_true(args[0]);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(letu_abort_obj, 0, 1, letu_abort);

/* ---------------- 模块表 ---------------- */
static const mp_rom_map_elem_t letu_globals[] = {
    { MP_ROM_QSTR(MP_QSTR___name__), MP_ROM_QSTR(MP_QSTR_letu) },
    { MP_ROM_QSTR(MP_QSTR_blink),    MP_ROM_PTR(&letu_blink_obj) },
    { MP_ROM_QSTR(MP_QSTR_motor),    MP_ROM_PTR(&letu_motor_obj) },
    { MP_ROM_QSTR(MP_QSTR_run12),    MP_ROM_PTR(&letu_run12_obj) },
    { MP_ROM_QSTR(MP_QSTR_stop),     MP_ROM_PTR(&letu_stop_obj) },
    { MP_ROM_QSTR(MP_QSTR_dir),      MP_ROM_PTR(&letu_dir_obj) },
    { MP_ROM_QSTR(MP_QSTR_abort),    MP_ROM_PTR(&letu_abort_obj) },
    { MP_ROM_QSTR(MP_QSTR_pwminfo),  MP_ROM_PTR(&letu_pwminfo_obj) },
    { MP_ROM_QSTR(MP_QSTR_enc),         MP_ROM_PTR(&letu_enc_obj) },
    { MP_ROM_QSTR(MP_QSTR_enc_raw),     MP_ROM_PTR(&letu_enc_raw_obj) },
    { MP_ROM_QSTR(MP_QSTR_enc_version), MP_ROM_PTR(&letu_enc_version_obj) },
    { MP_ROM_QSTR(MP_QSTR_enc_reset),   MP_ROM_PTR(&letu_enc_reset_obj) },
    { MP_ROM_QSTR(MP_QSTR_enc_sign),    MP_ROM_PTR(&letu_enc_sign_obj) },
    { MP_ROM_QSTR(MP_QSTR_encdbg),      MP_ROM_PTR(&letu_encdbg_obj) },
    { MP_ROM_QSTR(MP_QSTR_encinfo),     MP_ROM_PTR(&letu_encinfo_obj) },
    { MP_ROM_QSTR(MP_QSTR_adc),         MP_ROM_PTR(&letu_adc_obj) },
    { MP_ROM_QSTR(MP_QSTR_adc_err),     MP_ROM_PTR(&letu_adc_err_obj) },
    { MP_ROM_QSTR(MP_QSTR_beep),        MP_ROM_PTR(&letu_beep_obj) },
    { MP_ROM_QSTR(MP_QSTR_selftest),    MP_ROM_PTR(&letu_selftest_obj) },
    { MP_ROM_QSTR(MP_QSTR_ENC_PPR),     MP_ROM_INT(1040) },   /* 原库口径：每圈 1040 计数 */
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
