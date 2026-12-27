#include <PowerFeather.h>

using namespace PowerFeather;
using Wings::SIM7080G;

// Set knownOff only if the modem is off and the restart interval has elapsed.
// A host reset can leave the Wing running. Set supply to match JP1.
constexpr bool knownOff = false;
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

  SIM7080G modem{supply};
  Result result = knownOff ? modem.startFromKnownOff() : modem.attach();
  if (result != Result::Ok)
  {
    printf("Cannot reach the modem (%d). Check power and UART state before keying.\n",
           static_cast<int>(result));
    return;
  }

  SIM7080G::Identity id;
  if (modem.getIdentity(id) == Result::Ok)
    printf("Model %s\nFirmware %s\n", id.model, id.firmware);

  SIM7080G::SimState sim;
  result = modem.getSimState(sim);
  if (result == Result::Ok && sim == SIM7080G::SimState::Absent)
  {
    printf("No SIM inserted.\n");
  }
  else if (result == Result::Ok && sim == SIM7080G::SimState::Ready)
  {
    SIM7080G::SignalQuality signal;
    if (modem.getSignalQuality(signal) == Result::Ok)
      printf("CSQ %u,%u (99 means unknown)\n", signal.rssi, signal.ber);
    SIM7080G::Registration state;
    if (modem.getRegistration(state) == Result::Ok)
      printf("EPS registration %d (1 home, 5 roaming)\n", static_cast<int>(state));
  }
  else
  {
    printf("SIM unavailable or locked. Diagnostics do not need a data connection.\n");
  }

  // Hand the UART back to the host. The modem stays powered.
  if (modem.detach() != Result::Ok) printf("Modem cleanup failed.\n");
}

void loop()
{
  delay(1000);
}
