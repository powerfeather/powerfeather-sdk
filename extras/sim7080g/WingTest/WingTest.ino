// esp-emu fixture only. Never flash this image to a physical board.
#include <PowerFeather.h>
#include "Fixture.h"

void setup()
{
    runWingTest();
}

void loop()
{
    delay(1000);
}
