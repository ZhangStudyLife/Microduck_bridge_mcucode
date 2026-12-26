/* Exercise the same estimator, multi-pose solver and parameter loader as the board. */
#include "calibration.h"
#include "tilt.h"
#include "slots.h"
#include <assert.h>
#include <stdio.h>
#include <math.h>
#include <string.h>
static uint8_t pages[2][PAGE];
static unsigned cut = PAGE;
const void *param_page(unsigned index) { return pages[index]; }
int param_write(unsigned index, const void *data, unsigned n) {
    memset(pages[index], 0xff, PAGE);
    memcpy(pages[index], data, cut < n ? cut : n);
    return cut >= n;
}
static void parameters(void) {
    memset(pages, 0xff, sizeof(pages));
    Cal_Init();
    assert(Cal_Load() == 0 && !Cal_Save());
    cal_params.gyro_bias[0] = .21f;
    cal_params.flags = 1;
    assert(Cal_Save() && Cal_Save() && Cal_Load() == 1);
    for (cut = 0; cut < 76; cut++) {
        cal_params.gyro_bias[0] = .32f;
        assert(!Cal_Save());
        Cal_Init();
        assert(Cal_Load() == 1 && cal_params.gyro_bias[0] == .21f);
    }
    cut = PAGE;
    cal_params.gyro_bias[0] = .4f;
    assert(Cal_Save() && Cal_Load() == 2);
    pages[1][33] ^= 1;
    assert(Cal_Load() == 1 && cal_params.gyro_bias[0] == .21f);
    assert(!Cal_StartAccel());
    assert(Cal_Solve() == CAL_TOO_FEW);
    for (int i = 0; i < 25; i++) {
        float z = 1 - (2 * i + 1) / 25.f, w = sqrtf(1 - z * z);
        float a[] = {.05f + 1.03f * w * cosf(2.4f * i), -.03f + .98f * w * sinf(2.4f * i), .02f + 1.04f * z};
        assert(Cal_Collect() == CAL_OK);
        if (!i) {
            for (int j = 0; j < 5000; j++)
                Cal_Update(a, cal_params.gyro_bias);
            Cal_Pause();
            assert(!cal_status.samples && cal_status.state == CAL_WAIT);
        }
        for (int j = 0; j < 6250; j++)
            Cal_Update(a, cal_params.gyro_bias);
        assert(cal_status.error == CAL_OK && cal_status.poses == (unsigned)i + 1);
        if (!i) {
            assert(Cal_Collect() == CAL_OK);
            for (int j = 0; j < 6250; j++)
                Cal_Update(a, cal_params.gyro_bias);
            assert(cal_status.error == CAL_DUPLICATE);
        }
    }
    assert(Cal_Solve() == CAL_OK);
    for (int i = 0; i < 300 && cal_status.state == CAL_SOLVING; i++)
        Cal_Step();
    assert(cal_status.state == CAL_DONE && cal_status.fit_rms < .0001f && Cal_Save());
    Cal_Init();
    assert(Cal_Load() == 2 && cal_params.flags == 3 && fabsf(cal_params.accel_bias[0] - .05f) < .0001f);
    float a[] = {.05f, -.03f, 1.06f};
    Cal_Apply(a);
    assert(fabsf(a[0]) + fabsf(a[1]) + fabsf(a[2] - 1) < .0001f);
}
int main(void) {
    parameters();
    float q[4] = {1}, b[3] = {0}, level[] = {0, 0, 1};
    Tilt_Reset();
    Tilt_RestartCalibration();
    for (unsigned i = 0; i < 5000; i++) {
        float d = i * .00001f, slow[] = {sinf(d), 0, cosf(d)};
        float rate[] = {0, -.573f, .1f};
        assert(Tilt_Calibrate(rate, slow, b) <= 0);
    }
    Tilt_RestartCalibration();
    for (unsigned i = 0; i < 2000; i++) {
        float g[] = {.21f + (i % 2 ? .4f : -.4f), -.18f, .1f};
        assert(Tilt_Calibrate(g, level, b) == (i == 1999));
    }
    assert(fabsf(b[0] - .21f) < .0001f);
    for (unsigned i = 1; i <= 2000; i++) {
        if (i == 1000)
            tilt_adaptive = 1;
        float g[] = {90, 0, 0};
        float angle = (float)i * 0.001570796327f;
        float a[] = {0, sinf(angle), cosf(angle)};
        assert(Tilt_Update(g, a, .001f, 0, q));
        float upright = 1 - 2 * (q[1] * q[1] + q[2] * q[2]);
        assert(isfinite(upright) && fabsf(upright - cosf(angle)) < .003f);
    }
    puts("IMU: slow motion rejected, static gyro, full roll, multi-pose, interrupted saves OK");
}
