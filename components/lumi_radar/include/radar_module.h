/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#ifndef RADAR_MODULE_H
#define RADAR_MODULE_H

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "telemetry.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Shared task handles used by the module and its callers. */
extern TaskHandle_t radar_task_handler;
extern TaskHandle_t processing_task_handler;

/**
 * @brief Return the latest radar sample that is prepared for the database layer.
 *
 * The returned structure is a snapshot of the most recent presence event handled
 * by the radar module.
 *
 * @return Latest radar data snapshot.
 */


/**
 * @brief Initialize the radar sensor task.
 *
 * This function configures the sensor hardware and starts the frame acquisition
 * loop. The caller is responsible for creating the FreeRTOS task.
 */
void radar_init_start_task(void *pvParameters);

/**
 * @brief Process radar frames and update the presence state machine.
 *
 * This function waits for new frame notifications and forwards the captured
 * samples into the presence detection algorithm.
 */
void radar_processing_task(void *pvParameters);

#ifdef __cplusplus
}
#endif

#endif /* RADAR_MODULE_H */
