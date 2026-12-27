#include <PowerFeather.h>

using namespace PowerFeather;
using Wings::SIM7080G;

// Requires a provisioned SIM with SMS service. This sketch disables the
// modem's persistent PSM setting for RI wake. Select the actual JP1 setting.
// Set knownOff only if the modem is off and the restart interval has elapsed.
constexpr bool knownOff = false;
constexpr auto supply = SIM7080G::Supply::Boost;

SIM7080G modem{supply};
uint32_t pending = 0;
bool sleeping = false;

void ARDUINO_ISR_ATTR onRing()
{
  __atomic_store_n(&pending, 1, __ATOMIC_RELAXED);
}

void checkMailbox()
{
  SIM7080G::Unread<8> page;
  uint16_t first = 0;
  do
  {
    Result result = modem.listUnreadSms(page, first);
    if (result != Result::Ok)
    {
      printf("Mailbox query failed (%d).\n", static_cast<int>(result));
      return;
    }
    if (!first && !page.count) printf("No unread SMS.\n");
    for (size_t i = 0; i < page.count; ++i)
    {
      const uint16_t slot = page.slots[i];
      SIM7080G::Sms message;
      result = modem.readSms(slot, message);
      if (result != Result::Ok)
      {
        printf("Cannot decode or read SMS at slot %u (%d).\n", slot, int(result));
        continue;
      }
      // Avoid printing private contents or using sender numbers for authorization.
      // Reading preserves unread status. Delete only after durable handling.
      printf("Unread SMS at slot %u, %u UTF-8 bytes.\n", slot, unsigned(strlen(message.text)));
    }
    if (page.more) first = page.nextSlot;
  } while (page.more);
}

void setup()
{
  delay(1000);
  if (Board.init() != Result::Ok || Board.enable3V3(true) != Result::Ok ||
      (knownOff ? modem.startFromKnownOff() : modem.attach()) != Result::Ok ||
      modem.disablePsm() != Result::Ok ||
      modem.enableSmsNotifications(true) != Result::Ok)
  {
    printf("Check the modem, SIM and header supply.\n");
    return;
  }
  attachInterrupt(digitalPinToInterrupt(Mainboard::Pin::A2), onRing, FALLING);
  checkMailbox();
  sleeping = modem.allowUartSleep() == Result::Ok;
  if (!sleeping) printf("Could not put the modem to sleep.\n");
}

void loop()
{
  delay(20);
  if (!sleeping || !__atomic_exchange_n(&pending, 0, __ATOMIC_RELAXED)) return;
  // RI also signals other URCs. Keep 3V3 enabled and PSM disabled for RI.
  if (modem.wakeUart() != Result::Ok)
  {
    printf("Cannot wake the modem. Check its state before retrying.\n");
    sleeping = false;
    return;
  }
  checkMailbox();
  sleeping = modem.allowUartSleep() == Result::Ok;
  if (!sleeping) printf("Could not put the modem back to sleep.\n");
}
