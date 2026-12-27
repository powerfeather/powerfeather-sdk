#include <PowerFeather.h>

using namespace PowerFeather;
using Wings::SIM7080G;

// Requires a provisioned SIM with SMS service. This sketch disables the
// modem's persistent PSM setting for RI wake. Select the actual JP1 setting.
// Use ColdStart only if the modem is known off and safe to restart.
constexpr auto startup = SIM7080G::Startup::Resume;
constexpr auto supply = SIM7080G::Supply::Boost;

SIM7080G modem;
volatile bool pending = false;
bool sleeping = false;

void ARDUINO_ISR_ATTR onRing()
{
  pending = true;
}

void checkMailbox()
{
  uint16_t index;
  Result result = modem.getUnreadSmsIndex(index);
  if (result == Result::NotReady)
  {
    printf("No unread SMS.\n");
    return;
  }
  if (result != Result::Ok)
  {
    printf("Mailbox query failed (%d).\n", static_cast<int>(result));
    return;
  }
  char sender[22], text[321];
  result = modem.readSms(index, sender, sizeof(sender), text, sizeof(text));
  if (result == Result::Ok)
  {
    // Handle the message here. Avoid printing private contents or trusting
    // the sender's number as authorization to run commands.
    printf("Unread SMS at index %u, %u UTF-8 bytes.\n", index, unsigned(strlen(text)));
  }
  // Reading preserves unread status. Delete an individual record only
  // after the application has handled it successfully.
}

void setup()
{
  delay(1000);
  if (Board.init() != Result::Ok || Board.enable3V3(true) != Result::Ok ||
      modem.init(startup, supply) != Result::Ok ||
      modem.disablePsm() != Result::Ok ||
      modem.enableSmsNotifications(true) != Result::Ok)
  {
    printf("Check the modem, SIM and header supply.\n");
    return;
  }
  attachInterrupt(digitalPinToInterrupt(Mainboard::Pin::A2), onRing, FALLING);
  checkMailbox();
  sleeping = modem.sleep() == Result::Ok;
  if (!sleeping) printf("Could not put the modem to sleep.\n");
}

void loop()
{
  delay(20);
  if (!sleeping || !pending) return;
  pending = false;
  // RI also signals other URCs. Keep 3V3 enabled and PSM disabled for RI.
  if (modem.wake() != Result::Ok)
  {
    printf("Cannot wake the modem. Check its state before retrying.\n");
    sleeping = false;
    return;
  }
  checkMailbox();
  sleeping = modem.sleep() == Result::Ok;
  if (!sleeping) printf("Could not put the modem back to sleep.\n");
}
