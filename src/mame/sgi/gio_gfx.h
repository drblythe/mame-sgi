// license:BSD-3-Clause
// copyright-holders:blythe
/*
 * Graphics boards as cards for the graphics slot of the IRIS Indigo: the
 * entry board (LG1) and the Express family (GR2).
 */

#ifndef MAME_SGI_GIO_GFX_H
#define MAME_SGI_GIO_GFX_H

#pragma once

#include "bus/gio64/gio64.h"

DECLARE_DEVICE_TYPE(GIO_LG1,     device_gio64_card_interface)
DECLARE_DEVICE_TYPE(GIO_XS,      device_gio64_card_interface)
DECLARE_DEVICE_TYPE(GIO_XSZ,     device_gio64_card_interface)
DECLARE_DEVICE_TYPE(GIO_XS24,    device_gio64_card_interface)
DECLARE_DEVICE_TYPE(GIO_XS24Z,   device_gio64_card_interface)
DECLARE_DEVICE_TYPE(GIO_XZ,      device_gio64_card_interface)
DECLARE_DEVICE_TYPE(GIO_ELAN,    device_gio64_card_interface)
DECLARE_DEVICE_TYPE(GIO_EXTREME, device_gio64_card_interface)

DECLARE_DEVICE_TYPE(GIO_GR3_ELAN,    device_gio64_card_interface)
DECLARE_DEVICE_TYPE(GIO_GU1_EXTREME, device_gio64_card_interface)
DECLARE_DEVICE_TYPE(GIO_GR5_XZ,      device_gio64_card_interface)

// the boards an IRIS Indigo takes, and an Indigo2
void indigo_gfx_cards(device_slot_interface &device);
void indigo2_gfx_cards(device_slot_interface &device);

#endif // MAME_SGI_GIO_GFX_H
