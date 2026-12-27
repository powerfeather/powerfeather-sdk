#include <PowerFeather.h>

using namespace PowerFeather;
using Wings::SIM7080G;

// Select ColdStart only when you know the modem is off and safe to restart.
// A host reset can leave the Wing running. Set supply to match JP1.
constexpr auto startup = SIM7080G::Startup::Resume;
constexpr auto supply = SIM7080G::Supply::Boost;

void setup()
{
  delay(1000);

  // This example leaves charging and battery monitoring disabled.
  // The Wing still needs a battery supply. Restore header power on wake.
  if (Board.init() != Result::Ok || Board.enable3V3(true) != Result::Ok)
  {
    printf("Check the Mainboard and header supply.\n");
    return;
  }

  SIM7080G modem;
  Result result = modem.init(startup, supply);
  if (result != Result::Ok)
  {
    printf("Cannot reach the modem (%d). Check power and UART state before keying.\n",
           static_cast<int>(result));
    return;
  }

  char id[96];
  if (modem.getModel(id, sizeof(id)) == Result::Ok) printf("Model %s\n", id);
  if (modem.getFirmware(id, sizeof(id)) == Result::Ok) printf("Firmware %s\n", id);

  SIM7080G::SimState sim;
  if (modem.getSimState(sim) == Result::Ok && sim == SIM7080G::SimState::Ready)
  {
    uint8_t rssi, ber;
    if (modem.getSignalQuality(rssi, ber) == Result::Ok)
      printf("CSQ %u,%u (99 means unknown)\n", rssi, ber);
    SIM7080G::Registration state;
    if (modem.getRegistration(state) == Result::Ok)
      printf("EPS registration %d (1 home, 5 roaming)\n", static_cast<int>(state));
  }
  else
  {
    printf("SIM unavailable or locked. Diagnostics do not need a data connection.\n");
  }

  // Hand the UART back to the host. The modem stays powered.
  modem.deinit();
}

void loop()
{
  delay(1000);
}
