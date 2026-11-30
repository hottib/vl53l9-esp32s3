/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#pragma once

/**
 * @brief Health task entry point. Maintains system health information and logs it periodically.
 *
 * Bus/sensor diagnostic counters (bus_diag_*, sensor_diag_*) live in the
 * bus-diagnostics component (see bus_diagnostics.h) - this task only
 * aggregates them, along with wifi/mqtt/heap/CPU stats, into telemetry.
 *
 * @param arg Task argument.
 */
void health_task(void *arg);
