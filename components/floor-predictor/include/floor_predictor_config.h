/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#pragma once

#include "sdkconfig.h"

/*******************************************************************************
* Parameters of Elevator / building
*
* NUMBER_OF_FLOORS comes from Kconfig (main/Kconfig.projbuild, "Building /
* Elevator Parameters") - set via 'idf.py menuconfig'.
********************************************************************************/
#define NUMBER_OF_FLOORS CONFIG_MVP_NUMBER_OF_FLOORS
// #define FLOOR_HEIGHT     ((float)CONFIG_MVP_FLOOR_HEIGHT_CM / 100.0f)  // cm -> m, Kconfig has no float type
#define FLOOR_HEIGHT 2
