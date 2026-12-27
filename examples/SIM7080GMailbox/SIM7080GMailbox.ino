#include <PowerFeather.h>

using namespace PowerFeather;
using Wings::SIM7080G;

// Requires a provisioned SIM with SMS service. This sketch disables the
// modem's persistent PSM setting for RI wake. Select the actual JP1 setting.
// Use ColdStart only if the modem is known off and safe to restart.
constexpr auto startup = SIM7080G::Startup::Resume;
constexpr auto supply = SIM7080G::Supply::Boost;

SIM7080G modem;
uint32_t pending = 0;
bool sleeping = false;

void ARDUINO_ISR_ATTR onRing()
{
  __atomic_store_n(&pending, 1, __ATOMIC_RELAXED);
}

void checkMailbox()
{
  constexpr size_t capacity = 32;
  uint16_t indices[capacity];
  size_t count;
  bool more;
  Result result = modem.listUnreadSms(indices, capacity, count, more);
  if (result != Result::Ok)
  {
    printf("Mailbox query failed (%d).\n", static_cast<int>(result));
    return;
  }
  if (!count) printf("No unread SMS.\n");
  if (more) printf("Increase capacity to see the remaining unread messages.\n");
  for (size_t i = 0; i < count; ++i)
  {
    char sender[22], text[321];
    result = modem.readSms(indices[i], sender, sizeof(sender), text, sizeof(text));
    if (result != Result::Ok)
    {
      printf("Cannot decode or read SMS at index %u (%d).\n", indices[i], int(result));
      continue;
    }
    // Handle the message here. Avoid printing private contents or trusting
    // the sender's number as authorization to run commands. Reading preserves
    // unread status. Delete a record only after handling it successfully.
    printf("Unread SMS at index %u, %u UTF-8 bytes.\n", indices[i], unsigned(strlen(text)));
  }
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
  if (!sleeping || !__atomic_exchange_n(&pending, 0, __ATOMIC_RELAXED)) return;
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
