#include <General/StringRef.h>
#include <Platform/Event.h>
#include <Platform/Platform.h>

MessageType Event::GetTextDescription(const StringRef& str) noexcept
{
    str.copy("No pending events");
    return GenericMessage;
}
bool Event::AddEvent(EventType, uint16_t, CanAddress, uint8_t, const char*, ...) noexcept { return false; }
bool Event::StartProcessing() noexcept { return false; }
void Event::GetMacroFileName(const StringRef& fname) noexcept { fname.copy("event.g"); }
void Event::GetParameters(VariableSet&) noexcept {}
PrintPausedReason Event::GetDefaultPauseReason() noexcept { return PrintPausedReason::dontPause; }
void Event::FinishedProcessing() noexcept {}
