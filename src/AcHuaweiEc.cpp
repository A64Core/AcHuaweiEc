/*
 * Copyright (c) 2026, A64Core Contributors. All rights reserved.
 * Based on Linux drivers/platform/arm64/huawei-gaokun-ec.c and drivers/usb/typec/ucsi/ucsi.h:
 *   Copyright (c) 2024, Pengyu Luo.
 *   Copyright (c) 2017, Intel Corporation.
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOService.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOWorkLoop.h>

// Shared I2C transfer request ABI with AcQcomGeniI2c
struct AcI2cXferReq {
  uint16_t       addr;
  uint16_t       reserved;
  const uint8_t *txBuf;
  uint32_t       txLen;
  uint8_t       *rxBuf;
  uint32_t       rxLen;
};

// Shared GPIO IRQ callback ABI with AcQcomGpio
typedef void (*AcGpioIrqCallback) (void *context, uint32_t pin);
static constexpr uint32_t kAcGpioIrqLevelLow = 2u;

// Huawei EC I2C protocol constants (Linux drivers/platform/arm64/huawei-gaokun-ec.c)
static constexpr uint8_t kEcMasterUcsi  = 0x03u;
static constexpr uint8_t kEcMasterEvent = 0x06u;
static constexpr uint8_t kEcQueryCmd    = 0x84u;

static constexpr uint8_t kUcsiRegWrite  = 0xD2u;
static constexpr uint8_t kUcsiRegRead   = 0xD3u;
static constexpr uint8_t kUcsiDataWrite = 0xD4u;
static constexpr uint8_t kUcsiDataRead  = 0xD5u;

static constexpr uint8_t kEcEventUcsi = 0x21u;
static constexpr uint8_t kEcEventUsb  = 0x22u;

static constexpr uint32_t kUcsiRegSize   = 7u;
static constexpr uint32_t kUcsiReadSize  = 20u; // 4B CCI + 16B MSGI
static constexpr uint32_t kUcsiWriteSize = 24u; // 8B CTRL + 16B MSGO

// UCSI CCI / ACK_CC_CI bits (Linux drivers/usb/typec/ucsi/ucsi.h)
static constexpr uint32_t kUcsiCciConnMask   = 0x000000FEu;
static constexpr uint32_t kUcsiCciCmdDone    = (1u << 31);
static constexpr uint64_t kUcsiCmdAckCcCi    = 0x04ULL;
static constexpr uint64_t kUcsiAckConnChange = (1ULL << 16);
static constexpr uint64_t kUcsiAckCmdDone    = (1ULL << 17);

// Type-C orientation (CCX) and mux mode enums
static constexpr uint32_t kUsbcCcxNormal  = 0u;
static constexpr uint32_t kUsbcCcxReverse = 1u;
static constexpr uint32_t kUsbcCcxNone    = 2u;

static constexpr uint32_t kUsbcMuxNone  = 0u;
static constexpr uint32_t kUsbcMuxUsb2L = 1u;
static constexpr uint32_t kUsbcMuxDp4L  = 2u;
static constexpr uint32_t kUsbcMuxUsbDp = 3u;

struct __attribute__ ((packed)) HuaweiEcUcsiReg {
  uint8_t numPorts;
  uint8_t portUpdt;
  uint8_t portData[4];
  uint8_t checksum;
};

struct EcPortState {
  uint32_t ccx;
  uint32_t mux;
  uint8_t  dpam;
  uint8_t  hpdState;
  bool     valid;
};

static const char *
CcxName (uint32_t ccx)
{
  switch (ccx) {
    case kUsbcCcxNormal:
      return "NORMAL";
    case kUsbcCcxReverse:
      return "REVERSE";
    case kUsbcCcxNone:
      return "NONE";
    default:
      return "UNK";
  }
}

static const char *
MuxName (uint32_t mux)
{
  switch (mux) {
    case kUsbcMuxNone:
      return "NONE";
    case kUsbcMuxUsb2L:
      return "USB_2L";
    case kUsbcMuxDp4L:
      return "DP_4L";
    case kUsbcMuxUsbDp:
      return "USB_DP";
    default:
      return "UNK";
  }
}

static bool
ReadPropU32 (IOService *provider, const char *name, uint32_t &outVal)
{
  OSObject *obj = provider->getProperty (name);
  if (obj == nullptr) {
    return false;
  }
  if (OSData *data = OSDynamicCast (OSData, obj)) {
    if (data->getLength () >= 4u) {
      outVal = *(const uint32_t *)data->getBytesNoCopy ();
      return true;
    }
  } else if (OSNumber *num = OSDynamicCast (OSNumber, obj)) {
    outVal = num->unsigned32BitValue ();
    return true;
  }
  return false;
}

class AcHuaweiEc : public IOService {
OSDeclareDefaultStructors (AcHuaweiEc)

  public : virtual bool start (IOService *provider) override;
  virtual void     stop (IOService *provider) override;
  virtual void     free () override;
  virtual IOReturn callPlatformFunction (const OSSymbol *functionName, bool waitForFunction, void *param1, void *param2,
                                         void *param3, void *param4) override;

private:
  IOService          *mI2c           = nullptr;
  IOService          *mGpio          = nullptr;
  IOLock             *mEcLock        = nullptr;
  IOLock             *mStateLock     = nullptr;
  IOWorkLoop         *mWorkLoop      = nullptr;
  IOTimerEventSource *mFallbackTimer = nullptr;
  const OSSymbol     *mGetPortSym    = nullptr;

  uint16_t    mI2cAddr       = 0x38u;
  uint32_t    mIrqPin        = 103u;
  uint32_t    mSbuPin[2]     = {164u, 47u};
  uint32_t    mNumPorts      = 2u;
  uint32_t    mIrqCount      = 0u;
  bool        mIrqRegistered = false;
  bool        mPendingUcsiFb = false;
  EcPortState mPorts[2]      = {};

  IOReturn ecRequest (const uint8_t *txBuf, uint32_t txLen, uint8_t *rxBuf, uint32_t rxLen);
  IOReturn readUcsiReg (HuaweiEcUcsiReg *outReg);
  IOReturn panAck (int portIdx);
  IOReturn readUcsiCci (uint32_t *outCci);
  IOReturn writeUcsiAck (uint32_t cci);
  IOReturn queryEvent (uint8_t *outEventId);

  void        applySbuMux (uint32_t portIdx, uint32_t ccx);
  void        notifyUsbPhy (uint32_t portIdx, uint32_t ccx, uint32_t mux);
  void        refreshPorts (bool isBoot, bool sendAck);
  void        handleIrqEvent ();
  static void gpioIrqCallback (void *context, uint32_t pin);
  static void fallbackTimerAction (OSObject *owner, IOTimerEventSource *sender);
};

OSDefineMetaClassAndStructors (AcHuaweiEc, IOService)

  IOReturn AcHuaweiEc::ecRequest (const uint8_t *txBuf, uint32_t txLen, uint8_t *rxBuf, uint32_t rxLen)
{
  if ((mI2c == nullptr) || (txBuf == nullptr) || (rxBuf == nullptr) || (rxLen < 2u)) {
    return kIOReturnNotReady;
  }

  AcI2cXferReq req = {mI2cAddr, 0u, txBuf, txLen, rxBuf, rxLen};
  IOLockLock (mEcLock);
  IOReturn kr = mI2c->callPlatformFunction ("AcI2cTransfer", false, &req, nullptr, nullptr, nullptr);
  // Required EC recovery break between I2C transactions (2000-2500us)
  IOSleep (3);
  IOLockUnlock (mEcLock);

  if (kr != kIOReturnSuccess) {
    return kr;
  }
  if (rxBuf[0] != 0u) {
    IOLog ("AcHuaweiEc: EC cmd 0x%02x/0x%02x returned status=0x%02x\n", txBuf[0], txBuf[1], rxBuf[0]);
    return kIOReturnIOError;
  }
  return kIOReturnSuccess;
}

IOReturn
AcHuaweiEc::readUcsiReg (HuaweiEcUcsiReg *outReg)
{
  if (outReg == nullptr) {
    return kIOReturnBadArgument;
  }
  const uint8_t req[3]                  = {kEcMasterUcsi, kUcsiRegRead, 0x00u};
  uint8_t       resp[2u + kUcsiRegSize] = {};
  IOReturn      kr                      = ecRequest (req, sizeof (req), resp, sizeof (resp));
  if (kr != kIOReturnSuccess) {
    return kr;
  }
  bcopy (resp + 2u, outReg, kUcsiRegSize);
  return kIOReturnSuccess;
}

IOReturn
AcHuaweiEc::panAck (int portIdx)
{
  uint8_t data    = ((portIdx >= 0) && (portIdx < 8)) ? (uint8_t)(1u << portIdx) : 0u;
  uint8_t req[4]  = {kEcMasterUcsi, kUcsiRegWrite, 0x01u, data};
  uint8_t resp[2] = {};
  return ecRequest (req, sizeof (req), resp, sizeof (resp));
}

IOReturn
AcHuaweiEc::readUcsiCci (uint32_t *outCci)
{
  if (outCci == nullptr) {
    return kIOReturnBadArgument;
  }
  const uint8_t req[3]                   = {kEcMasterUcsi, kUcsiDataRead, 0x00u};
  uint8_t       resp[2u + kUcsiReadSize] = {};
  IOReturn      kr                       = ecRequest (req, sizeof (req), resp, sizeof (resp));
  if (kr != kIOReturnSuccess) {
    return kr;
  }
  uint32_t cci = (uint32_t)resp[2] | ((uint32_t)resp[3] << 8) | ((uint32_t)resp[4] << 16) | ((uint32_t)resp[5] << 24);
  *outCci      = cci;
  return kIOReturnSuccess;
}

IOReturn
AcHuaweiEc::writeUcsiAck (uint32_t cci)
{
  uint64_t cmd = kUcsiCmdAckCcCi;
  if ((cci & kUcsiCciConnMask) != 0u) {
    cmd |= kUcsiAckConnChange;
  }
  if ((cci & kUcsiCciCmdDone) != 0u) {
    cmd |= kUcsiAckCmdDone;
  }
  if (cmd == kUcsiCmdAckCcCi) {
    return kIOReturnSuccess;
  }

  uint8_t req[3u + kUcsiWriteSize] = {};
  req[0]                           = kEcMasterUcsi;
  req[1]                           = kUcsiDataWrite;
  req[2]                           = (uint8_t)kUcsiWriteSize;
  for (uint32_t i = 0; i < 8u; i++) {
    req[3u + i] = (uint8_t)((cmd >> (i * 8u)) & 0xFFu);
  }
  uint8_t resp[2] = {};
  return ecRequest (req, sizeof (req), resp, sizeof (resp));
}

IOReturn
AcHuaweiEc::queryEvent (uint8_t *outEventId)
{
  if (outEventId == nullptr) {
    return kIOReturnBadArgument;
  }
  const uint8_t req[3]  = {kEcMasterEvent, kEcQueryCmd, 0x00u};
  uint8_t       resp[3] = {};
  IOReturn      kr      = ecRequest (req, sizeof (req), resp, sizeof (resp));
  if (kr != kIOReturnSuccess) {
    return kr;
  }
  *outEventId = resp[2];
  return kIOReturnSuccess;
}

void
AcHuaweiEc::applySbuMux (uint32_t portIdx, uint32_t ccx)
{
  if ((mGpio == nullptr) || (portIdx >= 2u) || (ccx == kUsbcCcxNone)) {
    return;
  }
  uint32_t val = (ccx == kUsbcCcxReverse) ? 1u : 0u;
  (void)mGpio->callPlatformFunction ("AcGpioSetOutput", false, (void *)(uintptr_t)mSbuPin[portIdx],
                                     (void *)(uintptr_t)val, nullptr, nullptr);
}

void
AcHuaweiEc::notifyUsbPhy (uint32_t portIdx, uint32_t ccx, uint32_t mux)
{
  OSDictionary *match = IOService::serviceMatching ("AcQcomUsbPhy");
  if (match == nullptr) {
    return;
  }
  IOService *phy = IOService::copyMatchingService (match);
  match->release ();
  if (phy == nullptr) {
    return;
  }
  (void)phy->callPlatformFunction ("AcUsbPhySetTypec", false, (void *)(uintptr_t)portIdx, (void *)(uintptr_t)ccx,
                                   (void *)(uintptr_t)mux, nullptr);
  phy->release ();
}

void
AcHuaweiEc::refreshPorts (bool isBoot, bool sendAck)
{
  HuaweiEcUcsiReg ureg = {};
  IOReturn        kr   = readUcsiReg (&ureg);
  if (kr != kIOReturnSuccess) {
    IOLog ("AcHuaweiEc: UCSI_REG_READ failed kr=0x%x\n", kr);
    return;
  }

  uint32_t nPorts = ureg.numPorts;
  if ((nPorts == 0u) || (nPorts > 2u)) {
    nPorts = 2u;
  }
  mNumPorts = nPorts;

  bool        changed[2] = {false, false};
  EcPortState snap[2]    = {};

  IOLockLock (mStateLock);
  for (uint32_t i = 0; i < nPorts; i++) {
    uint8_t  dcc  = ureg.portData[i * 2u];
    uint8_t  ddi  = ureg.portData[i * 2u + 1u];
    uint32_t ccx  = dcc & 0x03u;
    uint32_t mux  = (dcc >> 2) & 0x03u;
    uint8_t  dpam = ddi & 0x0Fu;
    uint8_t  hpd  = (ddi >> 4) & 0x01u;

    bool updtBit = ((ureg.portUpdt & (1u << i)) != 0u);
    if (!mPorts[i].valid || (mPorts[i].ccx != ccx) || (mPorts[i].mux != mux) || updtBit) {
      changed[i] = true;
    }

    mPorts[i].ccx      = ccx;
    mPorts[i].mux      = mux;
    mPorts[i].dpam     = dpam;
    mPorts[i].hpdState = hpd;
    mPorts[i].valid    = true;
    snap[i]            = mPorts[i];
  }
  IOLockUnlock (mStateLock);

  IOLog ("AcHuaweiEc: %s ports=%u updt=0x%02x | p0: ccx=%s mux=%s dpam=%u hpd=%u | p1: ccx=%s mux=%s dpam=%u hpd=%u\n",
         isBoot ? "boot" : "event", nPorts, ureg.portUpdt, CcxName (snap[0].ccx), MuxName (snap[0].mux), snap[0].dpam,
         snap[0].hpdState, CcxName (snap[1].ccx), MuxName (snap[1].mux), snap[1].dpam, snap[1].hpdState);

  for (uint32_t i = 0; i < nPorts; i++) {
    if (isBoot || changed[i]) {
      applySbuMux (i, snap[i].ccx);
      if (!isBoot) {
        notifyUsbPhy (i, snap[i].ccx, snap[i].mux);
      }
    }
  }

  if (sendAck) {
    if (ureg.portUpdt != 0u) {
      for (uint32_t i = 0; i < nPorts; i++) {
        if ((ureg.portUpdt & (1u << i)) != 0u) {
          IOReturn ackKr = panAck ((int)i);
          if (ackKr != kIOReturnSuccess) {
            IOLog ("AcHuaweiEc: PAN ACK port %u failed kr=0x%x\n", i, ackKr);
          }
        }
      }
    } else if (!isBoot) {
      (void)panAck (-1);
    }
  }
}

void
AcHuaweiEc::handleIrqEvent ()
{
  mIrqCount++;
  for (uint32_t iter = 0; iter < 8u; iter++) {
    uint8_t  evId = 0;
    IOReturn kr   = queryEvent (&evId);
    if (kr != kIOReturnSuccess) {
      IOLog ("AcHuaweiEc: EC_QUERY failed kr=0x%x (irq#%u)\n", kr, mIrqCount);
      break;
    }
    if (evId == 0u) {
      break;
    }

    if (evId == kEcEventUsb) {
      mPendingUcsiFb = false;
      refreshPorts (false, true);
    } else if (evId == kEcEventUcsi) {
      uint32_t cci = 0;
      if (readUcsiCci (&cci) == kIOReturnSuccess) {
        uint32_t conn = (cci & kUcsiCciConnMask) >> 1;
        if ((conn != 0u) || (cci != 0x20000000u)) {
          IOLog ("AcHuaweiEc: EC_EVENT_UCSI cci=0x%08x conn=%u\n", cci, conn);
        }
        if ((conn != 0u) || ((cci & kUcsiCciCmdDone) != 0u)) {
          (void)writeUcsiAck (cci);
        }
        if (conn != 0u) {
          // Schedule fallback UCSI_REG_READ in 300ms in case EC_EVENT_USB does not follow
          mPendingUcsiFb = true;
          if (mFallbackTimer != nullptr) {
            mFallbackTimer->setTimeoutMS (300u);
          }
        }
      }
    } else if ((evId != 0x81u) && (evId != 0xA0u) && (evId != 0x23u)) {
      IOLog ("AcHuaweiEc: ignored EC event 0x%02x (irq#%u)\n", evId, mIrqCount);
    }

    // Stop draining once level-low IRQ pin deasserts
    if (mGpio != nullptr) {
      uint32_t pinVal = 1u;
      if ((mGpio->callPlatformFunction ("AcGpioGetInput", false, (void *)(uintptr_t)mIrqPin, &pinVal, nullptr,
                                        nullptr) == kIOReturnSuccess) &&
          (pinVal != 0u)) {
        break;
      }
    }
  }
}

void
AcHuaweiEc::gpioIrqCallback (void *context, uint32_t pin)
{
  (void)pin;
  AcHuaweiEc *self = (AcHuaweiEc *)context;
  if (self != nullptr) {
    self->handleIrqEvent ();
  }
}

void
AcHuaweiEc::fallbackTimerAction (OSObject *owner, IOTimerEventSource *sender)
{
  (void)sender;
  AcHuaweiEc *self = OSDynamicCast (AcHuaweiEc, owner);
  if ((self != nullptr) && self->mPendingUcsiFb) {
    self->mPendingUcsiFb = false;
    IOLog ("AcHuaweiEc: UCSI fallback refresh (no EC_EVENT_USB)\n");
    self->refreshPorts (false, true);
  }
}

bool
AcHuaweiEc::start (IOService *provider)
{
  if (!IOService::start (provider)) {
    return false;
  }

  mEcLock     = IOLockAlloc ();
  mStateLock  = IOLockAlloc ();
  mGetPortSym = OSSymbol::withCString ("AcEcGetPortState");
  if ((mEcLock == nullptr) || (mStateLock == nullptr) || (mGetPortSym == nullptr)) {
    return false;
  }

  uint32_t v = 0;
  if (ReadPropU32 (provider, "ec-i2c-addr", v) && (v <= 0x7Fu)) {
    mI2cAddr = (uint16_t)v;
  }
  if (ReadPropU32 (provider, "ec-irq-pin", v)) {
    mIrqPin = v;
  }
  if (ReadPropU32 (provider, "port0-sbu-pin", v)) {
    mSbuPin[0] = v;
  }
  if (ReadPropU32 (provider, "port1-sbu-pin", v)) {
    mSbuPin[1] = v;
  }

  OSDictionary *i2cMatch = IOService::serviceMatching ("AcQcomGeniI2c");
  if (i2cMatch != nullptr) {
    mI2c = IOService::waitForMatchingService (i2cMatch, 5000000000ULL);
    i2cMatch->release ();
  }
  if (mI2c == nullptr) {
    IOLog ("AcHuaweiEc: timed out waiting for AcQcomGeniI2c\n");
    return false;
  }

  OSDictionary *gpioMatch = IOService::serviceMatching ("AcQcomGpio");
  if (gpioMatch != nullptr) {
    mGpio = IOService::waitForMatchingService (gpioMatch, 5000000000ULL);
    gpioMatch->release ();
  }
  if (mGpio == nullptr) {
    IOLog ("AcHuaweiEc: timed out waiting for AcQcomGpio\n");
    return false;
  }

  // Configure EC IRQ pin as GPIO input with pull-up
  (void)mGpio->callPlatformFunction ("AcGpioConfigPin", true, (void *)(uintptr_t)mIrqPin, (void *)0u, (void *)3u,
                                     (void *)2u);

  // Read initial Type-C state of both ports and apply SBU mux immediately before publishing
  refreshPorts (true, true);

  // Set up fallback timer workloop for UCSI events without trailing USB event
  mWorkLoop = IOWorkLoop::workLoop ();
  if (mWorkLoop != nullptr) {
    mFallbackTimer = IOTimerEventSource::timerEventSource (this, &AcHuaweiEc::fallbackTimerAction);
    if (mFallbackTimer != nullptr) {
      if (mWorkLoop->addEventSource (mFallbackTimer) != kIOReturnSuccess) {
        mFallbackTimer->release ();
        mFallbackTimer = nullptr;
      }
    }
  }

  // Register and enable level-low IRQ on EC interrupt pin for live Type-C hotplug events
  IOReturn irqKr =
    mGpio->callPlatformFunction ("AcGpioRegisterIrq", true, (void *)(uintptr_t)mIrqPin,
                                 (void *)(uintptr_t)kAcGpioIrqLevelLow, (void *)&AcHuaweiEc::gpioIrqCallback, this);
  if (irqKr == kIOReturnSuccess) {
    mIrqRegistered = true;
    (void)mGpio->callPlatformFunction ("AcGpioEnableIrq", true, (void *)(uintptr_t)mIrqPin, (void *)1u, nullptr,
                                       nullptr);
    IOLog ("AcHuaweiEc: live IRQ enabled on GPIO %u (addr=0x%02x sbu=[%u,%u])\n", mIrqPin, mI2cAddr, mSbuPin[0],
           mSbuPin[1]);
  } else {
    IOLog ("AcHuaweiEc: WARNING failed to register IRQ on GPIO %u kr=0x%x\n", mIrqPin, irqKr);
  }

  registerService ();
  return true;
}

IOReturn
AcHuaweiEc::callPlatformFunction (const OSSymbol *functionName, bool waitForFunction, void *param1, void *param2,
                                  void *param3, void *param4)
{
  if ((functionName != nullptr) && (functionName == mGetPortSym)) {
    uint32_t  portIdx = (uint32_t)(uintptr_t)param1;
    uint32_t *outCcx  = (uint32_t *)param2;
    uint32_t *outMux  = (uint32_t *)param3;
    if ((portIdx >= 2u) || (outCcx == nullptr) || (outMux == nullptr)) {
      return kIOReturnBadArgument;
    }

    IOLockLock (mStateLock);
    bool valid = mPorts[portIdx].valid;
    if (valid) {
      *outCcx = mPorts[portIdx].ccx;
      *outMux = mPorts[portIdx].mux;
    }
    IOLockUnlock (mStateLock);
    return valid ? kIOReturnSuccess : kIOReturnNotReady;
  }

  return IOService::callPlatformFunction (functionName, waitForFunction, param1, param2, param3, param4);
}

void
AcHuaweiEc::stop (IOService *provider)
{
  if (mIrqRegistered && (mGpio != nullptr)) {
    (void)mGpio->callPlatformFunction ("AcGpioEnableIrq", false, (void *)(uintptr_t)mIrqPin, (void *)0u, nullptr,
                                       nullptr);
    mIrqRegistered = false;
  }
  if (mFallbackTimer != nullptr) {
    mFallbackTimer->cancelTimeout ();
    if (mWorkLoop != nullptr) {
      mWorkLoop->removeEventSource (mFallbackTimer);
    }
    mFallbackTimer->release ();
    mFallbackTimer = nullptr;
  }
  IOService::stop (provider);
}

void
AcHuaweiEc::free ()
{
  if (mWorkLoop != nullptr) {
    mWorkLoop->release ();
    mWorkLoop = nullptr;
  }
  if (mI2c != nullptr) {
    mI2c->release ();
    mI2c = nullptr;
  }
  if (mGpio != nullptr) {
    mGpio->release ();
    mGpio = nullptr;
  }
  if (mGetPortSym != nullptr) {
    mGetPortSym->release ();
    mGetPortSym = nullptr;
  }
  if (mStateLock != nullptr) {
    IOLockFree (mStateLock);
    mStateLock = nullptr;
  }
  if (mEcLock != nullptr) {
    IOLockFree (mEcLock);
    mEcLock = nullptr;
  }
  IOService::free ();
}
