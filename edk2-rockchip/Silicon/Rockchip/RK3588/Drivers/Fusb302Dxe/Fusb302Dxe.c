/** @file
 *
 *  USB Type-C VBUS policy for an FUSB302 port controller.
 *
 *  UEFI has no Type-C stack, so rather than always powering the port, this
 *  driver checks once what is attached and only turns VBUS on for a sink.
 *  A source on the other end (a USB host such as a PC or a tablet, or a
 *  charger) keeps it off, so that both ends never drive VBUS at once.
 *  The CC measurements follow the Linux fusb302 driver.
 *
 *  Copyright (c) 2026, Meari <275577454+Meari-Prototype@users.noreply.github.com>
 *
 *  SPDX-License-Identifier: BSD-2-Clause-Patent
 *
 **/

#include <Library/DebugLib.h>
#include <Library/GpioLib.h>
#include <Library/MemoryAllocationLib.h>
#include <Library/PcdLib.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Library/UefiLib.h>

#include <Protocol/I2cMaster.h>
#include <Protocol/RockchipI2cMasterProtocol.h>

#define FUSB302_REG_DEVICE_ID  0x01
#define FUSB302_REG_SWITCHES0  0x02
#define FUSB302_REG_MEASURE    0x04
#define FUSB302_REG_POWER      0x0B
#define FUSB302_REG_RESET      0x0C
#define FUSB302_REG_STATUS0    0x40

#define FUSB302_SWITCHES0_CC2_PU_EN  BIT7
#define FUSB302_SWITCHES0_CC1_PU_EN  BIT6
#define FUSB302_SWITCHES0_MEAS_CC2   BIT3
#define FUSB302_SWITCHES0_MEAS_CC1   BIT2
#define FUSB302_SWITCHES0_CC2_PD_EN  BIT1
#define FUSB302_SWITCHES0_CC1_PD_EN  BIT0

#define FUSB302_POWER_ALL     0x0F
#define FUSB302_RESET_SW_RES  BIT0

#define FUSB302_STATUS0_VBUSOK       BIT7
#define FUSB302_STATUS0_COMP         BIT5
#define FUSB302_STATUS0_BC_LVL_MASK  (BIT1 | BIT0)

//
// MEASURE.MDAC levels (42 mV steps) for the default Rp current, as in Linux:
// a CC pin above 1.638 V is open, between 0.21 V and 1.638 V it sees Rd.
//
#define FUSB302_MDAC_OPEN_RD  38
#define FUSB302_MDAC_RD_RA    4

//
// Settling time after changing the CC switches or the comparator level.
//
#define FUSB302_SETTLE_US  1000

typedef enum {
  TypeCPartnerNone,
  TypeCPartnerSource,
  TypeCPartnerSink
} TYPEC_PARTNER;

typedef struct {
  UINTN                OperationCount;
  EFI_I2C_OPERATION    SetRegisterOp;
  EFI_I2C_OPERATION    ReadOp;
} FUSB302_READ_REQUEST;

STATIC CONST CHAR8  *mPartnerNames[] = { "none", "source", "sink" };

STATIC EFI_I2C_MASTER_PROTOCOL  *mI2cMaster;

STATIC
EFI_STATUS
Fusb302Write (
  IN UINT8  Register,
  IN UINT8  Value
  )
{
  UINT8                   Buffer[2];
  EFI_I2C_REQUEST_PACKET  Request;

  Buffer[0] = Register;
  Buffer[1] = Value;

  Request.OperationCount             = 1;
  Request.Operation[0].Flags         = 0;
  Request.Operation[0].LengthInBytes = sizeof (Buffer);
  Request.Operation[0].Buffer        = Buffer;

  return mI2cMaster->StartRequest (
                       mI2cMaster,
                       FixedPcdGet8 (PcdFusb302Address),
                       &Request,
                       NULL,
                       NULL
                       );
}

STATIC
EFI_STATUS
Fusb302Read (
  IN  UINT8  Register,
  OUT UINT8  *Value
  )
{
  FUSB302_READ_REQUEST  Request;

  Request.OperationCount              = 2;
  Request.SetRegisterOp.Flags         = 0;
  Request.SetRegisterOp.LengthInBytes = 1;
  Request.SetRegisterOp.Buffer        = &Register;
  Request.ReadOp.Flags                = I2C_FLAG_READ;
  Request.ReadOp.LengthInBytes        = 1;
  Request.ReadOp.Buffer               = Value;

  return mI2cMaster->StartRequest (
                       mI2cMaster,
                       FixedPcdGet8 (PcdFusb302Address),
                       (EFI_I2C_REQUEST_PACKET *)&Request,
                       NULL,
                       NULL
                       );
}

STATIC
EFI_STATUS
Fusb302Measure (
  IN  UINT8  Switches0,
  IN  UINT8  Mdac,
  OUT UINT8  *Status0
  )
{
  EFI_STATUS  Status;

  Status = Fusb302Write (FUSB302_REG_SWITCHES0, Switches0);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  Status = Fusb302Write (FUSB302_REG_MEASURE, Mdac);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  gBS->Stall (FUSB302_SETTLE_US);

  return Fusb302Read (FUSB302_REG_STATUS0, Status0);
}

STATIC
EFI_STATUS
Fusb302DetectPartner (
  OUT TYPEC_PARTNER  *Partner
  )
{
  STATIC CONST UINT8  MeasCc[] = { FUSB302_SWITCHES0_MEAS_CC1, FUSB302_SWITCHES0_MEAS_CC2 };
  STATIC CONST UINT8  PullUp[] = { FUSB302_SWITCHES0_CC1_PU_EN, FUSB302_SWITCHES0_CC2_PU_EN };
  EFI_STATUS          Status;
  UINT8               Status0;
  UINTN               Cc;

  *Partner = TypeCPartnerNone;

  //
  // VBUS from the other end.
  //
  Status = Fusb302Read (FUSB302_REG_STATUS0, &Status0);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  if ((Status0 & FUSB302_STATUS0_VBUSOK) != 0) {
    *Partner = TypeCPartnerSource;
    return EFI_SUCCESS;
  }

  //
  // Rp from the other end, seen through our Rd.
  //
  for (Cc = 0; Cc < ARRAY_SIZE (MeasCc); Cc++) {
    Status = Fusb302Measure (
               FUSB302_SWITCHES0_CC1_PD_EN | FUSB302_SWITCHES0_CC2_PD_EN | MeasCc[Cc],
               0,
               &Status0
               );
    if (EFI_ERROR (Status)) {
      return Status;
    }

    if ((Status0 & FUSB302_STATUS0_BC_LVL_MASK) != 0) {
      *Partner = TypeCPartnerSource;
      return EFI_SUCCESS;
    }
  }

  //
  // Rd from the other end, seen through our Rp. Below the Rd range is Ra
  // (an active cable), which does not make a sink.
  //
  for (Cc = 0; Cc < ARRAY_SIZE (MeasCc); Cc++) {
    Status = Fusb302Measure (PullUp[Cc] | MeasCc[Cc], FUSB302_MDAC_OPEN_RD, &Status0);
    if (EFI_ERROR (Status)) {
      return Status;
    }

    if ((Status0 & FUSB302_STATUS0_COMP) != 0) {
      continue;
    }

    Status = Fusb302Measure (PullUp[Cc] | MeasCc[Cc], FUSB302_MDAC_RD_RA, &Status0);
    if (EFI_ERROR (Status)) {
      return Status;
    }

    if ((Status0 & FUSB302_STATUS0_COMP) != 0) {
      *Partner = TypeCPartnerSink;
      return EFI_SUCCESS;
    }
  }

  return EFI_SUCCESS;
}

STATIC
VOID
Fusb302SetVbus (
  IN BOOLEAN  Enable
  )
{
  GpioPinWrite (FixedPcdGet8 (PcdFusb302VbusGpioBank), FixedPcdGet8 (PcdFusb302VbusGpioPin), Enable);
  GpioPinSetDirection (FixedPcdGet8 (PcdFusb302VbusGpioBank), FixedPcdGet8 (PcdFusb302VbusGpioPin), GPIO_PIN_OUTPUT);
}

STATIC
VOID
Fusb302ApplyVbusPolicy (
  VOID
  )
{
  EFI_STATUS     Status;
  UINT8          DeviceId;
  TYPEC_PARTNER  Partner;

  //
  // VBUS stays off unless a sink is found.
  //
  Fusb302SetVbus (FALSE);

  Status = Fusb302Read (FUSB302_REG_DEVICE_ID, &DeviceId);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "Fusb302: Device not responding. Status=%r\n", Status));
    return;
  }

  Status = Fusb302Write (FUSB302_REG_RESET, FUSB302_RESET_SW_RES);
  if (!EFI_ERROR (Status)) {
    Status = Fusb302Write (FUSB302_REG_POWER, FUSB302_POWER_ALL);
  }

  if (!EFI_ERROR (Status)) {
    gBS->Stall (FUSB302_SETTLE_US);
    Status = Fusb302DetectPartner (&Partner);
  }

  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "Fusb302: Detection failed. Status=%r\n", Status));
    Fusb302Write (FUSB302_REG_RESET, FUSB302_RESET_SW_RES);
    return;
  }

  DEBUG ((DEBUG_INFO, "Fusb302: Device ID 0x%02x, partner: %a\n", DeviceId, mPartnerNames[Partner]));

  if (Partner == TypeCPartnerSink) {
    //
    // Keep presenting Rp, so that a source plugged in later sees a source
    // and leaves VBUS alone.
    //
    Fusb302Write (FUSB302_REG_SWITCHES0, FUSB302_SWITCHES0_CC1_PU_EN | FUSB302_SWITCHES0_CC2_PU_EN);
    Fusb302SetVbus (TRUE);
  } else {
    //
    // Back to the reset state (Rd), as the OS finds it after a cold boot.
    //
    Fusb302Write (FUSB302_REG_RESET, FUSB302_RESET_SW_RES);
  }
}

STATIC
VOID
EFIAPI
Fusb302I2cMasterRegistrationEvent (
  IN EFI_EVENT  Event,
  IN VOID       *Context
  )
{
  EFI_STATUS                    Status;
  EFI_HANDLE                    *Handles;
  UINTN                         NumHandles;
  ROCKCHIP_I2C_MASTER_PROTOCOL  *RockchipI2cMaster;
  UINTN                         Index;

  Status = gBS->LocateHandleBuffer (
                  ByProtocol,
                  &gRockchipI2cMasterProtocolGuid,
                  NULL,
                  &NumHandles,
                  &Handles
                  );
  if (EFI_ERROR (Status)) {
    return;
  }

  for (Index = 0; Index < NumHandles; Index++) {
    Status = gBS->HandleProtocol (
                    Handles[Index],
                    &gRockchipI2cMasterProtocolGuid,
                    (VOID **)&RockchipI2cMaster
                    );
    if (EFI_ERROR (Status) || (RockchipI2cMaster->Bus != FixedPcdGet8 (PcdFusb302Bus))) {
      continue;
    }

    Status = gBS->HandleProtocol (
                    Handles[Index],
                    &gEfiI2cMasterProtocolGuid,
                    (VOID **)&mI2cMaster
                    );
    if (EFI_ERROR (Status)) {
      DEBUG ((DEBUG_ERROR, "Fusb302: No I2C master on bus %u. Status=%r\n", RockchipI2cMaster->Bus, Status));
      break;
    }

    Fusb302ApplyVbusPolicy ();
    gBS->CloseEvent (Event);
    break;
  }

  FreePool (Handles);
}

EFI_STATUS
EFIAPI
Fusb302DxeInitialize (
  IN EFI_HANDLE        ImageHandle,
  IN EFI_SYSTEM_TABLE  *SystemTable
  )
{
  VOID  *Registration;

  EfiCreateProtocolNotifyEvent (
    &gRockchipI2cMasterProtocolGuid,
    TPL_CALLBACK,
    Fusb302I2cMasterRegistrationEvent,
    NULL,
    &Registration
    );

  return EFI_SUCCESS;
}
