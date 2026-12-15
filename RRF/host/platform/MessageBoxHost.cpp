#include <GCodes/GCodeBuffer/GCodeBuffer.h>
#include <Platform/MessageBox.h>
#include <Platform/RepRap.h>

constexpr ObjectModelTableEntry MessageBox::objectModelTable[] = {};
constexpr uint8_t MessageBox::objectModelTableDescriptor[] = {0};

DEFINE_GET_OBJECT_MODEL_TABLE(MessageBox)

uint32_t MessageBox::nextSeq = 0;
MessageBox* _ecv_null MessageBox::mboxList = nullptr;
ReadWriteLock MessageBox::mboxLock;

uint32_t MessageBox::Create(const char* _ecv_array, const char* _ecv_array, int,
                            float, AxesBitmap, MessageBoxLimits* _ecv_null) noexcept
{
    WriteLocker locker(mboxLock);
    const uint32_t seq = ++nextSeq;
    reprap.StateUpdated();
    return seq;
}

bool MessageBox::Acknowledge(uint32_t, bool& wasBlocking, bool& shouldAbort) noexcept
{
    wasBlocking = false;
    shouldAbort = false;
    return false;
}

bool MessageBox::CheckTimeout() noexcept { return false; }

void MessageBoxLimits::GetIntegerLimits(GCodeBuffer&, bool defaultIsString) THROWS(GCodeException)
{
    minVal.SetInt(0);
    maxVal.SetInt(0);
    if (defaultIsString) defaultVal.Release();
    else defaultVal.SetInt(0);
    choices.Release();
}

void MessageBoxLimits::GetFloatLimits(GCodeBuffer&) THROWS(GCodeException)
{
    minVal.SetFloat(0.0f, 1);
    maxVal.SetFloat(0.0f, 1);
    defaultVal.SetFloat(0.0f, 1);
    choices.Release();
}
