// esp-emu fixture only. Never flash this image to a physical board.
bool testHttps();
#include "../../../../extras/sim7080g/WingTest/Fixture.h"

extern "C" void app_main()
{
    runWingTest();
}
