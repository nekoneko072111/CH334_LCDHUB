/* Host only: use gcc -x c, not a second main in MounRiver's source tree. */
#include <assert.h>
#include <stdio.h>
#include "hub_guard.h"
#include "bsp_power.h"
#include "hub_calibration.h"

/* Reference fixtures for the old bench captures, not product defaults. */
static const HubCalibration nominal = {0};
static const HubCalibration bench = {
    .port = {{200,1440,91818}, {185,1382,90268}, {115,832,91473}},
    .up_ratio = 91567, .p2_reference = 99040
};

static unsigned pwm[PWR_NUM];
static uint8_t biased_ports;
void BSP_ADC_PortBias(uint8_t ports) { biased_ports = ports; }

void BSP_Power_SetDuty(uint8_t ch, uint16_t duty)
{
    assert(ch < PWR_NUM && duty <= 1000);
    pwm[ch] = duty;
    assert(!pwm[PWR_A] || !pwm[PWR_B]);
}

void BSP_Power_Off(uint8_t ch) { BSP_Power_SetDuty(ch, 0); }
void BSP_Power_AllOff(void)
{
    for (unsigned i = 0; i < PWR_NUM; ++i) BSP_Power_Off(i);
}

static void check_measurement(void)
{
    AdcBlock b = { .sum = {
        [IDX_PC_I] = 30 * 64, [IDX_P1_I] = 3932, [IDX_P2_I] = 1966, [IDX_P3_I] = 32,
        [IDX_P1_V] = 1552 * 64, [IDX_P2_V] = 1500 * 64, [IDX_P3_V] = 1400 * 64,
        [IDX_PC_V] = 1560 * 64, [IDX_ADP_V] = 1590 * 64
    } };
    HubReading r;
    HubMeasure(&nominal, &b, 7, 0, SUPPLY_ADP, &r);
    assert(r.ma[0] == 1000 && r.ma[1] == 500 && r.ma[2] == 8);
    assert(r.ma[3] == 0 && r.ma[4] == 1508 && r.reverse_code == 1920);
    assert(r.mv[0] == 5002 && r.mv[1] == 4834 && r.mv[2] == 4512);
    assert(r.mv[3] == 5027 && r.mv[4] == 5124);
    b.sum[IDX_PC_I] = 0;
    HubMeasure(&nominal, &b, 5, 0, SUPPLY_PC, &r);
    assert(r.ma[1] == 0 && r.ma[3] == 1008 && r.ma[4] == 0);
    b.sum[IDX_P1_I] = 4095 * 64;
    HubMeasure(&nominal, &b, 1, 0, SUPPLY_PC, &r);
    assert(r.ma[0] == 66650);

    b.sum[IDX_P1_I] = 3483;
    b.sum[IDX_P1_V] = 30564;
    HubMeasure(&bench, &b, 1, 0, SUPPLY_PC, &r);
    assert(r.ma[0] < 350);
    b.sum[IDX_P1_I] = 7112;
    b.sum[IDX_P1_V] = 95325;
    HubMeasure(&bench, &b, 1, 0, SUPPLY_PC, &r);
    assert(r.ma[0] < 15);
    b.sum[IDX_P1_I] += 1966;
    HubMeasure(&bench, &b, 1, 0, SUPPLY_PC, &r);
    assert(r.ma[0] > 485 && r.ma[0] < 515);
    /* Captured unloaded at approximately 4.45 V upstream. */
    AdcBlock idle = { .sum = {0xdde, 0xece, 0x18b2, 0x1999, 0x156a4,
                                0x15902, 0xf4, 0x157a0, 0x15886} };
    HubMeasure(&bench, &idle, 7, 0, SUPPLY_PC, &r);
    assert(r.ma[HUB_UP] < 10 && r.mv[HUB_UP] == 4447);
    /* Empty sockets with weak pull-downs, followed by simulated P2 load. */
    AdcBlock biased = { .sum = {90783,90303,89381,90565,98630,99132,317,98724,99014} };
    HubMeasure(&bench, &biased, 7, 7, SUPPLY_PC, &r);
    assert(!r.bias_fault && r.ma[HUB_UP] < 12);
    unsigned up = r.reverse_code;
    biased.sum[IDX_P2_I] += 453;
    biased.sum[IDX_PC_I] -= 453;
    HubMeasure(&bench, &biased, 7, 7, SUPPLY_PC, &r);
    assert(r.ma[HUB_P2] >= 96 && r.ma[HUB_P2] <= 104);
    assert(r.ma[HUB_UP] >= 96 && r.ma[HUB_UP] < 112 && r.reverse_code == up - 453);
    biased.sum[IDX_P2_I] = 7106;
    HubMeasure(&bench, &biased, 7, 7, SUPPLY_PC, &r);
    assert(r.bias_fault == 2);
    /* A change in VBUS alone is not reverse current. PA0 increasing
     * relative to that same VBUS is still a backfeed signal. */
    biased.sum[IDX_PC_V] += 2000;
    biased.sum[IDX_PC_I] += 453 + 1831;
    HubMeasure(&bench, &biased, 5, 5, SUPPLY_PC, &r);
    assert(!r.bias_fault && r.ma[HUB_P2] == 0);
    assert(r.reverse_code + 1 >= up && r.reverse_code <= up + 1);
    biased.sum[IDX_PC_I] += 7 * 64;
    HubMeasure(&bench, &biased, 5, 5, SUPPLY_PC, &r);
    assert(r.reverse_code > up + 6 * 64);
    biased.sum[IDX_PC_I] = 0;
    HubMeasure(&bench, &biased, 5, 5, SUPPLY_PC, &r);
    assert(r.bias_fault == 8);
    /* Two real display windows from the same board and ADC calibration.
     * VBUS fell enough that even PA2's absolute ADC code went DOWN. */
    const AdcBlock empty = { .sum = {90864,90382,89455,90642,98704,99215,327,98847,99091} };
    const AdcBlock p2 = { .sum = {87074,87229,87011,87473,95251,96100,326,95387,95292} };
    HubMeasure(&bench, &empty, 7, 7, SUPPLY_PC, &r);
    assert(!r.bias_fault && r.ma[HUB_P2] == 2 && r.ma[HUB_UP] == 5);
    up = r.reverse_code;
    HubMeasure(&bench, &p2, 7, 7, SUPPLY_PC, &r);
    assert(!r.bias_fault && r.ma[HUB_P1] == 3 && r.ma[HUB_P2] == 220 && r.ma[HUB_P3] == 0);
    assert(r.ma[HUB_UP] == 223 && r.ma[HUB_ADP] == 0 && r.reverse_code < up);
    assert(r.mv[HUB_P2] == 4798 && r.mv[HUB_UP] == 4839);
    HubMeasureDisplay(&bench, &p2, 7, 7, SUPPLY_PC, &r);
    assert(r.ma[HUB_P2] == 207 && r.ma[HUB_UP] == 210);
    HubMeasureDisplay(&bench, &empty, 7, 7, SUPPLY_PC, &r);
    assert(r.ma[HUB_P2] == 2 && r.ma[HUB_UP] == 5);
    HubMeasure(&nominal, &b, 1, 0, SUPPLY_PC, &r);
    assert(r.ma[0] > 2000);
}

static void check_p2_zero(void)
{
    /* Captured with P2 unplugged, one load on P1 or P3 respectively. */
    AdcBlock p1 = { .sum = {87355,87460,86615,88306,95201,96334,329,95644,95890} };
    const AdcBlock p3 = { .sum = {87572,88189,86773,87859,95688,96510,270,95547,96072} };
    HubReading r;
    HubMeasureDisplay(&bench, &p1, 7, 7, SUPPLY_PC, &r);
    assert(r.ma[HUB_P1] == 197 && r.ma[HUB_P2] == 1 && r.ma[HUB_UP] == 198);
    HubMeasureDisplay(&bench, &p3, 7, 7, SUPPLY_PC, &r);
    assert(r.ma[HUB_P3] == 174 && r.ma[HUB_P2] == 0 && r.ma[HUB_UP] == 174);
    HubMeasureDisplay(&bench, &p1, 7, 7, SUPPLY_ADP, &r);
    assert(r.ma[HUB_P2] == 13 && r.ma[HUB_ADP] == 210);
    HubMeasureDisplay(&bench, &p1, 5, 5, SUPPLY_PC, &r);
    assert(!r.ma[HUB_P2] && r.ma[HUB_UP] == 197);

    /* A real extra 5 mA must remain visible even below the size of the trim. */
    p1.sum[IDX_P2_I] += 23;
    HubMeasureDisplay(&bench, &p1, 7, 7, SUPPLY_PC, &r);
    assert(r.ma[HUB_P2] == 6 && r.ma[HUB_UP] == 203);

    /* An uncompensated 355 mA still trips P2; only the display is trimmed. */
    p1.sum[IDX_P2_I] = 86615 + 1548;
    HubMeasureDisplay(&bench, &p1, 2, 2, SUPPLY_PC, &r);
    assert(r.ma[HUB_P2] < 350);
    HubMeasure(&bench, &p1, 2, 2, SUPPLY_PC, &r);
    assert(r.ma[HUB_P2] == 355);
    HubOcp o = {0};
    for (int i = 0; i < 2; ++i) assert(!HubTrips(&o, &r, SUPPLY_PC, 2));
    assert(HubTrips(&o, &r, SUPPLY_PC, 2) == 2);
    p1.sum[IDX_P2_I] = 0;
    HubMeasureDisplay(&bench, &p1, 7, 7, SUPPLY_PC, &r);
    assert(!r.ma[HUB_P2] && r.bias_fault == 2);
}

static void check_limits(void)
{
    HubOcp o = {0};
    HubReading r = { .ma = {350, 50, 0} };
    for (int i = 0; i < 4; ++i) assert(!HubTrips(&o, &r, SUPPLY_PC, 7));
    r.ma[1] = 51;
    assert(!HubTrips(&o, &r, SUPPLY_PC, 7));
    assert(!HubTrips(&o, &r, SUPPLY_PC, 7));
    assert(HubTrips(&o, &r, SUPPLY_PC, 7) == 7);
    r = (HubReading){ .ma = {1600, 1600, 1600} };
    for (int i = 0; i < 4; ++i) assert(!HubTrips(&o, &r, SUPPLY_ADP, 7));
    r.ma[2]++;
    for (int i = 0; i < 2; ++i) assert(!HubTrips(&o, &r, SUPPLY_ADP, 7));
    assert(HubTrips(&o, &r, SUPPLY_ADP, 7) == 7);
    r = (HubReading){ .ma = {0, 0, 1651} };
    assert(!HubTrips(&o, &r, SUPPLY_ADP, 7));
    assert(!HubTrips(&o, &r, SUPPLY_ADP, 7));
    assert(HubTrips(&o, &r, SUPPLY_ADP, 7) == 4);
    r.ma[2] = 3300;
    assert(HubTrips(&o, &r, SUPPLY_ADP, 7) == 4);
}

static void check_empty_start(void)
{
    /* Real first two block sums from the empty P1 trip. The old image did
     * not log the per-block edges, so exercise distinct slopes explicitly. */
    AdcBlock first = { .sum = {90706,390,541,4290,16142,98896,340,1365,1261} };
    AdcBlock next = { .sum = {90883,395,556,7142,91992,99204,339,1336,1233} };
    HubReading r;
    HubOcp ocp = {0};
    HubMeasure(&bench, &first, 1, 0, SUPPLY_PC, &r);
    assert(r.mv[0] == 813 && r.ma[0] == 742);
    assert(HubTrips(&ocp, &r, SUPPLY_PC, 1) == 1);

    first.step[IDX_P1_V] = 1100;
    HubMeasure(&bench, &first, 1, 0, SUPPLY_PC, &r);
    assert(r.mv[0] == 813 && r.ma[0] > 350 && r.ma[0] < 700);
    ocp = (HubOcp){0};
    assert(!HubTrips(&ocp, &r, SUPPLY_PC, 1) && ocp.port[0] == 1);
    HubMeasure(&bench, &next, 1, 0, SUPPLY_PC, &r);
    assert(!HubTrips(&ocp, &r, SUPPLY_PC, 1) && !ocp.port[0]);

    /* A corroborating forward current, a stalled/falling VBUS or a large
     * residual still trips on this very block, even during the ramp. */
    first.sum[IDX_PC_I] -= 3500;
    HubMeasure(&bench, &first, 1, 0, SUPPLY_PC, &r);
    assert(r.ma[0] == 742 && HubTrips(&ocp, &r, SUPPLY_PC, 1) == 1);
    first.sum[IDX_PC_I] += 3500;
    first.step[IDX_P1_V] = -200;
    HubMeasure(&bench, &first, 1, 0, SUPPLY_PC, &r);
    assert(r.ma[0] == 742);
    first.step[IDX_P1_V] = 1100;
    first.sum[IDX_P1_I] += 1600;
    HubMeasure(&bench, &first, 1, 0, SUPPLY_PC, &r);
    ocp = (HubOcp){0};
    assert(HubTrips(&ocp, &r, SUPPLY_PC, 1) == HUB_ALL_PORTS);
    first.sum[IDX_P1_I] = 18000;
    HubMeasure(&bench, &first, 1, 1, SUPPLY_PC, &r);
    unsigned settled_ma = r.ma[0];
    first.step[IDX_P1_V] = 0;
    HubMeasure(&bench, &first, 1, 1, SUPPLY_PC, &r);
    assert(settled_ma == r.ma[0] && r.ma[0] >= 700);

    /* Fourth empty-board reset on the new image: sums AND edges recorded. */
    AdcBlock edge = { .sum = {90650,323,486,4239,16115,98829,274,1325,1208},
                      .step = {1,0,0,109,1144,-2,0,0,0} };
    AdcBlock charged = { .sum = {90828,327,495,7288,94058,99151,269,1301,1185},
                         .step = {0,0,0,0,273,3,0,0,0} };
    ocp = (HubOcp){0};
    HubMeasure(&bench, &edge, 1, 0, SUPPLY_PC, &r);
    assert(r.ma[0] == 481 && r.mv[0] == 811 && !HubTrips(&ocp, &r, SUPPLY_PC, 1));
    assert(ocp.port[0] == 1 && ocp.total == 1);
    HubMeasure(&bench, &charged, 1, 0, SUPPLY_PC, &r);
    assert(r.ma[0] < 20 && r.mv[0] == 4736 && !HubTrips(&ocp, &r, SUPPLY_PC, 1));
    assert(!ocp.port[0] && !ocp.total);
    edge.step[IDX_P1_V] = 0;
    HubMeasure(&bench, &edge, 1, 0, SUPPLY_PC, &r);
    assert(r.ma[0] == 730 && HubTrips(&ocp, &r, SUPPLY_PC, 1) == 1);
}

static uint16_t ticks = 65500;  /* TIM2 wraps in the first soft start */

static void sample(HubGuard *g, HubReading *r)
{
    HubGuard_Sample(g, r, ticks);
    for (unsigned i = 0; i < 8; ++i) HubGuard_Ramp(g, ++ticks);
}

static void running(HubGuard *g, HubReading *r)
{
    BSP_Power_AllOff();
    *g = (HubGuard){0};
    *r = (HubReading){ .mv = {0, 0, 0, 5000, 0}, .reverse_code = 10 * 64 };
    for (unsigned i = 0; i < 26; ++i) {
        sample(g, r);
        for (unsigned j = 0; j < 3; ++j) r->mv[j] = pwm[j] ? 4930 : 0;
    }
    assert(g->supply == SUPPLY_PC && pwm[PWR_B] == 1000 && g->enabled == 7);
}

static void check_guard(void)
{
    HubGuard g = {0};
    HubReading r = { .mv = {5000, 0, 0, 5000, 0} };
    for (int i = 0; i < 640; ++i) {
        sample(&g, &r);
        assert(!pwm[PWR_B] && !g.enabled);
    }
    assert(g.alarm == ALARM_VBUS);
    running(&g, &r);
    r.bias_fault = 2;
    sample(&g, &r);
    assert(g.alarm == ALARM_ADC && !g.enabled && !pwm[PWR_B]);
    running(&g, &r);
    r.mv[4] = 5100;
    sample(&g, &r);
    assert(!g.enabled && !pwm[PWR_A] && !pwm[PWR_B]);
    for (int i = 0; i < 8; ++i) sample(&g, &r);
    assert(!pwm[PWR_A]);  /* residual charge */
    r.mv[0] = r.mv[1] = r.mv[2] = 0;
    sample(&g, &r);
    sample(&g, &r);
    assert(!pwm[PWR_A]);
    sample(&g, &r);
    assert(pwm[PWR_A] && g.supply == SUPPLY_ADP);
    r.reverse_code += 7 * 64;
    sample(&g, &r);
    assert(g.alarm == ALARM_REVERSE && !pwm[PWR_A] && !g.ramp);
    running(&g, &r);
    r.mv[1] = 5201;
    sample(&g, &r);
    assert(g.alarm == ALARM_REVERSE && !pwm[PWR_B] && !g.enabled);
    running(&g, &r);
    r.ma[1] = 360;
    sample(&g, &r);
    sample(&g, &r);
    assert(!g.faults);
    r.ma[1] = 0;
    sample(&g, &r);
    r.ma[1] = 360;
    for (int i = 0; i < 3; ++i) sample(&g, &r);
    assert(g.faults == 2 && !pwm[1] && g.enabled == 5);
    r.mv[1] = r.ma[1] = 0;
    for (int i = 0; i < 800; ++i) sample(&g, &r);
    assert(g.faults == 2 && !pwm[1] && g.enabled == 5);
    r.ma[0] = r.ma[2] = 450;
    sample(&g, &r);
    assert(g.alarm == ALARM_TOTAL && !pwm[PWR_B] && !g.enabled);
    running(&g, &r);
    r.mv[2] = 900;
    sample(&g, &r);
    assert(g.faults == 4 && !pwm[2]);
    r.mv[4] = 5600;
    sample(&g, &r);
    assert(g.alarm == ALARM_INPUT && !g.enabled);
    running(&g, &r);
    r.mv[4] = 4700;
    sample(&g, &r);
    assert(g.supply == SUPPLY_PC && !pwm[PWR_A]);
    r.mv[4] = 0;
    r.mv[3] = 4100;
    sample(&g, &r);
    assert(g.supply == SUPPLY_OFF && !g.enabled && !pwm[PWR_B]);

    /* A trip in the middle of a ramp must cancel all subsequent PWM steps. */
    g = (HubGuard){0};
    r = (HubReading){ .mv = {0, 0, 0, 5000, 0} };
    for (unsigned i = 0; i < 8; ++i) sample(&g, &r);
    assert(g.ramp && pwm[0] && pwm[0] < 1000);
    r.ma[0] = 720;
    sample(&g, &r);
    assert(!g.ramp && !pwm[0] && g.faults == 1);
    r.mv[2] = 4200;
    sample(&g, &r);
    assert(g.alarm == ALARM_VBUS && !pwm[PWR_B]);
}

enum Scenario {
    CLEAN, REFERENCE, POWERED, ADAPTER, LOADED, SHORTED, NO_BIAS, UNSTABLE,
    REVERSE, BAD_UP, LATE_ADAPTER, DRAIN_FAULT, TRANSIENT, DROOP, COLLAPSE,
    FAST_DRAIN, LOAD_RELEASE, BIG_SHIFT, LATE_LOAD, DRAIN_SHORT, BOARD, BOARD_LOAD
};

static void check_auto(enum Scenario mode)
{
    HubAutoZero z = {0};
    HubGuard g = {0};
    HubCalibration cal = {0};
    uint16_t now = 65400;
    unsigned saved = 0, drain = 0, glitches = 0;
    BSP_Power_AllOff();
    biased_ports = 0;
    for (unsigned k = 0; k < 1600 && !saved && !g.alarm; ++k) {
        AdcBlock b = { .sum = {95000,100,220,150,0,100000,0,0,0} };
        if (mode == ADAPTER) b.sum[IDX_ADP_V] = 99000;
        if (mode == POWERED) b.sum[IDX_P2_V] = 96500;
        if (mode == BAD_UP) b.sum[IDX_PC_I] = 0;
        if (mode == LOADED || mode == BIG_SHIFT) assert(!pwm[1] && !pwm[2]);
        if (mode == DROOP || mode == COLLAPSE) assert(!pwm[2]);
        if (mode == LATE_ADAPTER && biased_ports) b.sum[IDX_ADP_V] = 99000;
        if (mode == DRAIN_FAULT && z.phase == CAL_DRAIN) b.sum[IDX_PC_I] = 0;
        if (pwm[0]) {
            b.sum[IDX_P1_V] = 99000;
            b.sum[IDX_P1_I] = biased_ports ? 99990 : 5410;
            if (mode == LOADED) b.sum[IDX_PC_I] -= 400;
            if (mode == SHORTED) b.sum[IDX_PC_I] -= 4000;
            if (mode == REVERSE) b.sum[IDX_PC_I] += 500;
            if (mode == UNSTABLE && (k & 1)) b.sum[IDX_P1_I] += 500;
            if (mode == BIG_SHIFT) b.sum[IDX_PC_V] += 500;
            if (mode == TRANSIENT && !pwm[1] &&
                (uint16_t)(now - g.ramp_start) >= HUB_TICKS(20) && glitches < 2) {
                b.sum[IDX_PC_I] -= 300;
                ++glitches;
            }
        }
        if (pwm[1]) {
            b.sum[IDX_P2_V] = 99000;
            b.sum[IDX_P2_I] = biased_ports ? 83160 : 7110;
            if (mode == DROOP) b.sum[IDX_P2_V] = 93000;
            if (mode == COLLAPSE) b.sum[IDX_P2_V] = 32000;
        }
        if (pwm[2]) {
            b.sum[IDX_P3_V] = 99000;
            b.sum[IDX_P3_I] = biased_ports && mode != NO_BIAS ? 96030 : 3700;
            if (mode == LATE_LOAD && z.phase == CAL_BIASED && z.count >= 15)
                b.sum[IDX_PC_I] -= 200;
            if (mode == TRANSIENT && z.phase == CAL_RAW && z.count == 16 && glitches == 2) {
                b.sum[IDX_P3_V] -= 8000;
                b.sum[IDX_P2_I] += 300;
                ++glitches;
            }
        }
        if (mode == REFERENCE || mode == FAST_DRAIN || mode == LOAD_RELEASE || mode == DRAIN_SHORT) {
            /* Model the fully discharged port floors. Replay PA0/PC0 from
             * the bench's empty discharge tail, then its powered window. */
            b = (AdcBlock){ .sum = {90815,323,486,300,1200,98967,319,1325,1208} };
            if (pwm[0]) { b.sum[IDX_PC_I] = 90770; b.sum[IDX_PC_V] = 99138; }
            if (pwm[0]) { b.sum[IDX_P1_I] = 7367; b.sum[IDX_P1_V] = 98478; }
            if (pwm[1]) { b.sum[IDX_P2_I] = 7107; b.sum[IDX_P2_V] = 99026; }
            if (pwm[2]) { b.sum[IDX_P3_I] = 4273; b.sum[IDX_P3_V] = 98749; }
            if (biased_ports && pwm[2]) {
                b = (AdcBlock){ .sum = {90770,90320,89400,90561,98630,99138,319,98722,99012} };
                if (z.discard) b.sum[IDX_P2_I] = 49563;  /* range transition */
            }
            if (z.phase == CAL_DRAIN && k < 290) {
                static const AdcBlock tail[] = {
                    { .sum = {90825,88423,87232,88515,97105,99179,321,97322,97358} },
                    { .sum = {90827,84491,82673,84273,92655,99171,325,93164,92467} },
                    { .sum = {90814,80805,78645,80402,88450,99153,321,89238,87943} }
                };
                if (drain < 3) b = tail[drain++];
                else b.sum[IDX_P3_V] = 5000;
                if (mode == FAST_DRAIN) b.sum[IDX_P2_V] = 2000;
                if (mode == LOAD_RELEASE) b.sum[IDX_PC_I] += 180;
                if (mode == DRAIN_SHORT) b.sum[IDX_PC_I] -= 2000;
            }
        }
        if (mode == LATE_LOAD && g.hold_ports) b.sum[IDX_PC_I] = 94800;
        if (mode == BOARD || mode == BOARD_LOAD) {
            /* Second board: measured idle baseline, P1, P1+2, then three
             * consecutive raw 27 mA readings with all sockets empty. */
            static const AdcBlock all_on[] = {
                { .sum = {90305,4327,7166,7374,96661,96962,0,96139,96668} },
                { .sum = {90306,4341,7172,7363,96651,96966,0,96142,96664} },
                { .sum = {90303,4326,7159,7369,96643,96951,0,96116,96658} }
            };
            b = (AdcBlock){ .sum = {90427,0,0,0,18,96923,6,9,12} };
            if (pwm[0]) b = (AdcBlock){ .sum = {90403,0,0,7274,96692,97055,0,0,0} };
            if (pwm[1]) b = (AdcBlock){ .sum = {90342,0,7160,7356,96662,96994,0,0,96468} };
            if (pwm[2]) {
                b = all_on[k % 3];
                if (biased_ports)
                    b = (AdcBlock){ .sum = {90309,89747,88953,87952,96791,96967,0,96146,96667} };
                if (mode == BOARD_LOAD) b.sum[IDX_PC_I] -= 145;
            }
            if (z.phase == CAL_DRAIN && drain < 3) {
                static const AdcBlock tail[] = {
                    { .sum = {90427,4235,6989,7210,95001,97055,0,94437,94961} },
                    { .sum = {90441,4027,6632,6858,90288,97095,0,89655,90131} },
                    { .sum = {90420,3854,6326,6539,85964,97055,0,85249,85683} }
                };
                b = tail[drain++];
            }
        }
        saved = HubAutoZero_Sample(&z, &cal, &g, &b, now);
        assert(!pwm[PWR_A]);
        for (unsigned j = 0; j < 8; ++j) HubGuard_Ramp(&g, ++now);
        if (mode == SHORTED && b.sum[IDX_P1_V]) assert(g.alarm == ALARM_TOTAL);
    }
    assert(!biased_ports && !g.enabled && !g.ramp);
    for (unsigned j = 0; j < PWR_NUM; ++j) assert(!pwm[j]);
    if (mode == BOARD) {
        assert(saved && !g.alarm && drain == 3 && HubCalibrationValid(&cal));
        assert(cal.up_ratio == 93298 && z.peak_window_ma > 25 && z.reference_ma == 25);
        const AdcBlock restart = { .sum = {90308,89749,88951,87947,96794,96964,0,96146,96672} };
        HubReading r;
        HubMeasure(&cal, &restart, 7, 7, SUPPLY_PC, &r);
        assert(!r.bias_fault && r.ma[HUB_UP] < 5 && r.mv[HUB_UP] == 4883);
        return;
    }
    if (mode != CLEAN && mode != REFERENCE && mode != TRANSIENT) {
        static const HubAlarm reason[] = {
            [POWERED] = ALARM_VBUS, [ADAPTER] = ALARM_CAL_SOURCE, [LOADED] = ALARM_CAL_LOAD,
            [SHORTED] = ALARM_TOTAL, [NO_BIAS] = ALARM_CAL_DATA, [UNSTABLE] = ALARM_CAL_DATA,
            [REVERSE] = ALARM_REVERSE, [BAD_UP] = ALARM_CAL_DATA,
            [LATE_ADAPTER] = ALARM_CAL_SOURCE, [DRAIN_FAULT] = ALARM_ADC,
            [DROOP] = ALARM_CAL_PORT, [COLLAPSE] = ALARM_CAL_PORT,
            [FAST_DRAIN] = ALARM_CAL_LOAD, [LOAD_RELEASE] = ALARM_CAL_LOAD,
            [BIG_SHIFT] = ALARM_CAL_LOAD, [LATE_LOAD] = ALARM_CAL_LOAD, [DRAIN_SHORT] = ALARM_TOTAL,
            [BOARD_LOAD] = ALARM_CAL_LOAD
        };
        assert(!saved && g.alarm == reason[mode]);
        if (mode == DROOP || mode == COLLAPSE) assert(g.faults == 2);
        if (mode == FAST_DRAIN || mode == LOAD_RELEASE) assert(drain == 2);
        if (mode == DRAIN_SHORT) assert(drain == 1);
        if (mode == BOARD_LOAD) assert(!drain && z.phase == CAL_RAW);
        return;
    }
    if (mode == TRANSIENT) assert(glitches == 3);
    assert(saved && !g.alarm && HubCalibrationValid(&cal));
    HubReading r;
    if (mode == REFERENCE) {
        assert(z.elapsed >= 293);
        const AdcBlock empty = { .sum = {90770,90320,89400,90561,98630,99138,319,98722,99012} };
        HubMeasure(&cal, &empty, 7, 7, SUPPLY_PC, &r);
        assert(r.pc_ma == 45 && !r.ma[HUB_UP]);
        /* Check the empty-board P1 spike against learned, not hand-set, zeros. */
        AdcBlock first = { .sum = {90650,323,486,4239,16115,98829,274,1325,1208},
                           .step = {1,0,0,109,1144,-2,0,0,0} };
        AdcBlock next = { .sum = {90828,327,495,7288,94058,99151,269,1301,1185},
                          .step = {0,0,0,0,273,3,0,0,0} };
        HubOcp ocp = {0};
        HubMeasure(&cal, &first, 1, 0, SUPPLY_PC, &r);
        assert(r.ma[0] < 700 && !HubTrips(&ocp, &r, SUPPLY_PC, 1));
        HubMeasure(&cal, &next, 1, 0, SUPPLY_PC, &r);
        assert(r.ma[0] < 30 && !HubTrips(&ocp, &r, SUPPLY_PC, 1));
        first.sum[IDX_PC_I] -= 3500;
        HubMeasure(&cal, &first, 1, 0, SUPPLY_PC, &r);
        assert(HubTrips(&ocp, &r, SUPPLY_PC, 1) == 1);
        return;
    }
    assert(cal.up_ratio == 95000 && cal.port[0].ratio == 101000);
    assert(cal.port[1].ratio == 84000 && cal.port[2].ratio == 97000);
    AdcBlock b = { .sum = {95000,3700,7110,5410,99000,100000,0,99000,99000} };
    HubMeasure(&cal, &b, 7, 0, SUPPLY_PC, &r);
    assert(r.ma[HUB_UP] <= 3);
    b.sum[1] = 96030;
    b.sum[2] = 83160;
    b.sum[3] = 99990;
    HubMeasure(&cal, &b, 7, 7, SUPPLY_PC, &r);
    assert(!r.bias_fault && !r.ma[HUB_UP]);
    b.sum[2] += 897;
    HubMeasure(&cal, &b, 7, 7, SUPPLY_PC, &r);
    assert(r.ma[1] == 200 && r.ma[HUB_UP] == 200);
    cal.port[0].slope_per_v = 100000;
    assert(!HubCalibrationValid(&cal));
}

int main(void)
{
    check_measurement();
    check_p2_zero();
    check_empty_start();
    check_limits();
    check_guard();
    for (int i = CLEAN; i <= BOARD_LOAD; ++i) check_auto(i);
    puts("PASS: two empty-board replays, transients, 18 faults, 200mA after calibration, P1 ramp, OCP, ADC, guard");
}
