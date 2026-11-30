/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#include "unity.h"

void telemetry_queue_tests_link(void);

void app_main(void)
{
    telemetry_queue_tests_link();
    unity_run_all_tests();
}
