#include "board.h"
#include "hal.h"
#include "recorder.h"

int main(void)
{
    board_init();
    recorder_init();
    hal_leds(0, recorder_errors() != 0);
    for (;;) {
        /* INT1 stays high until the sample is read, so polling the pin cannot miss one */
        if (board_imu_ready())
            recorder_sample();
        recorder_idle();
        hal_watchdog();
    }
}
