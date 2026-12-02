#include "wokwi-api.h"
#include <stddef.h>

static const uint8_t coefficients[] = {
    0x01,0x98,0xff,0xb8,0xc7,0xd1,0x7f,0xe5,0x7f,0xf5,0x5a,
    0x71,0x18,0x2e,0x00,0x04,0x80,0x00,0xdd,0xf9,0x0b,0x34
};

static const uint32_t trial_press[] = {1800,15800,29800,43800,57800,72600,75100,80000,81200};
static const uint16_t bounce_step_ms[] = {0,4,8,12,16};
static const int32_t slopes[] = {60,160,60,60};
static pin_t button, dial, sda_force;
static timer_t signal_timer;
static uint8_t reg;
static uint8_t bytes[3];
static bool expect_register;
static uint8_t stored_temp;
static uint16_t last_ut = 28899;

static uint32_t ms(void) { return (uint32_t)(get_sim_nanos() / 1000000u); }

static bool range(uint32_t now, uint32_t begin, uint32_t end)
{
    return begin <= now && now < end;
}

static bool provide_ack(uint32_t now)
{
    return now >= 380u && !range(now,62000,62700) && !range(now,89500,90000);
}

static int32_t temperature_b5(uint16_t ut)
{
    int32_t x = ((int32_t)ut - 23153) * 32757 >> 15;
    return x - (8711 * 2048) / (x + 2868);
}

static int32_t reference_pressure(uint16_t ut, uint32_t up, unsigned oss)
{
    int32_t b6 = temperature_b5(ut) - 4000;
    int32_t square = b6*b6 >> 12;
    int32_t x1 = 4*square >> 11;
    int32_t x2 = -72*b6 >> 11;
    int32_t b3 = ((1632+x1+x2) * (1 << oss) + 2) >> 2;
    x1 = -14383*b6 >> 13;
    x2 = 6190*square >> 16;
    int32_t b4 = (int32_t)(((int64_t)32741 * (((x1+x2+2)>>2) + 32768)) >> 15);
    int64_t b7 = ((int64_t)up-b3) * (50000u>>oss);
    int32_t p = b7 < 0x80000000LL ? (int32_t)(2*b7/b4) : (int32_t)(b7/b4*2);
    x1 = (p >> 8)*(p >> 8);
    x1 = x1*3038 >> 16;
    x2 = -7357*p >> 16;
    return p+((x1+x2+3791)>>4);
}

static uint32_t pressure_word(uint16_t ut, int32_t pressure, unsigned oss)
{
    uint32_t lo = 25000u * (1u << oss);
    uint32_t hi = 45000u * (1u << oss);
    while (lo < hi) {
        uint32_t mid = (lo+hi)/2u;
        if (reference_pressure(ut, mid, oss) < pressure) lo=mid+1u;
        else hi=mid;
    }
    return lo << (8u-oss);
}

static void measure(uint8_t control)
{
    uint32_t now = ms();
    bool warm = range(now, trial_press[2]+5000u, trial_press[2]+10500u);
    if (control == 0x2e) {
        last_ut = warm ? 29031u : 28899u;
        bytes[0]=(uint8_t)(last_ut >> 8);
        bytes[1]=(uint8_t)last_ut;
        bytes[2]=0;
        return;
    }
    if ((control & 0x3fu) != 0x34u) return;
    int32_t pressure = 104000;
    for (unsigned i = 0; i < sizeof(slopes)/sizeof(slopes[0]); ++i) {
        uint32_t beginning = trial_press[i] + 2000u;
        if (range(now, beginning, beginning+8400u)) {
            pressure -= slopes[i]*(int32_t)(now-beginning)/1000;
            if (i==3 && range(now,beginning+3750u,beginning+4100u)) pressure += 600;
            break;
        }
    }
    uint32_t word = pressure_word(last_ut,pressure,control>>6);
    bytes[0]=(uint8_t)(word >> 16);
    bytes[1]=(uint8_t)(word >> 8);
    bytes[2]=(uint8_t)word;
}

static bool connect(void *context, uint32_t address, bool read)
{
    (void)context;
    (void)address;
    if (!read) expect_register=true;
    return provide_ack(ms());
}

static uint8_t read_byte(void *context)
{
    (void)context;
    uint8_t index=reg++;
    if (index == 0xd0) return range(ms(),90000,90900) ? 0x54 : 0x55;
    if (index >= 0xaa && index < 0xc0) return coefficients[index-0xaa];
    if (index >= 0xf6 && index <= 0xf8) return bytes[index-0xf6];
    return 0;
}

static bool write_byte(void *context, uint8_t data)
{
    (void)context;
    if (expect_register) {
        reg=data;
        expect_register=false;
    } else {
        if (reg == 0xf4) measure(data);
        ++reg;
    }
    return true;
}

static bool held(uint32_t now, uint32_t start)
{
    if (!range(now,start,start+90u)) return false;
    uint32_t age=now-start;
    for (unsigned i=0; i<sizeof(bounce_step_ms)/sizeof(bounce_step_ms[0])-1; ++i) {
        if (age < bounce_step_ms[i+1]) return i%2==0;
    }
    return true;
}

static bool pressed(uint32_t now)
{
    for (unsigned i=0; i<sizeof(trial_press)/sizeof(trial_press[0]); ++i) {
        if (held(now,trial_press[i])) return true;
    }
    if (now >= 100000u && now < 222000u) {
        uint32_t index = (now-100000u)/2900u;
        uint32_t variation = (index*137u)%271u;
        if (index < 42u) return held(now,100000u+2900u*index+variation);
    }
    return false;
}

static void drive_inputs(void *context)
{
    (void)context;
    uint32_t now=ms();
    bool down=pressed(now);
    static bool last_down;
    static bool previous_stuck;
    if (down != last_down) pin_mode(button,down ? OUTPUT_LOW : INPUT);
    last_down=down;
    bool stuck=range(now,86000u,87000u);
    if (stuck != previous_stuck) pin_mode(sda_force,stuck ? OUTPUT_LOW : INPUT);
    previous_stuck=stuck;
    uint8_t output=range(now,4600u,13500u) ? 2u : range(now,72700u,74500u) ? 0u : 1u;
    if (stored_temp != output) {
        static const float voltages[] = {0.0f,2.2222222f,5.0f};
        pin_dac_write(dial,voltages[output]);
        stored_temp=output;
    }
}

void chip_init(void)
{
    button=pin_init("KEY",INPUT);
    dial=pin_init("DIAL",ANALOG);
    sda_force=pin_init("SDA_FORCE",INPUT);
    i2c_config_t config = {.address=0x77,.scl=pin_init("SCL",INPUT_PULLUP),.sda=pin_init("SDA",INPUT_PULLUP),
        .connect=connect,.read=read_byte,.write=write_byte};
    i2c_init(&config);
    const timer_config_t signals = {.callback=drive_inputs,.user_data=NULL};
    signal_timer=timer_init(&signals);
    drive_inputs(NULL);
    timer_start(signal_timer,1000u,true);
}
