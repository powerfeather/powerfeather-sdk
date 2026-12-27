// esp-emu fixture only. Never flash this image to a physical board.
bool testHttps();
#include "../../arduino/WingTest/Fixture.h"

extern "C" void app_main()
{
    runWingTest();
}
