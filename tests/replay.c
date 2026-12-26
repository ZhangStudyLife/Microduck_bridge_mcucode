/* Offline benchmark runner, one 1 kHz trace per process. Binary float32 in and out. */
#include "tilt.h"
#include <stdio.h>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

int main(int argc, char **argv) {
    tilt_adaptive = argc > 1 && argv[1][0] == '1';
#ifdef _WIN32
    _setmode(_fileno(stdin), _O_BINARY);
    _setmode(_fileno(stdout), _O_BINARY);
#endif
    float input[6], q[4], bias[3] = {0};
    unsigned sample = 0, calibrated = 0;
    Tilt_Reset();
    Tilt_RestartCalibration();
    while (fread(input, sizeof(input), 1, stdin) == 1) {
        if (sample > 200 && !calibrated && Tilt_Calibrate(input, input + 3, bias) > 0) {
            calibrated = sample;
            fprintf(stderr, "bias learned at %.3f s: %.6f %.6f %.6f deg/s\n", sample * .001, bias[0], bias[1],
                    bias[2]);
        }
        for (int i = 0; i < 3; i++)
            input[i] -= bias[i];
        if (!Tilt_Update(input, input + 3, .001f, 0, q))
            return 1;
        if (fwrite(q, sizeof(q), 1, stdout) != 1)
            return 2;
        sample++;
    }
    return ferror(stdin) || !sample;
}
