/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

#include <stdint.h>

#include "unity.h"

#include "telemetry.h"

/* Referenced by test_main.c so this translation unit is kept by the linker. */
void telemetry_queue_tests_link(void)
{
}

static void drain_queue(void)
{
    telemetry_message_t message;
    QueueHandle_t queue = telemetry_queue_get();

    while (xQueueReceive(queue, &message, 0) == pdTRUE) {
    }
}

void setUp(void)
{
    telemetry_queue_deinit();
    TEST_ASSERT_NOT_NULL(telemetry_queue_create());
}

void tearDown(void)
{
    telemetry_queue_deinit();
}

TEST_CASE("telemetry_enqueue copies a valid message", "[telemetry]")
{
    const uint8_t input[] = {1, 2, 3, 4, 5};
    telemetry_message_t message = {0};

    TEST_ASSERT_EQUAL(
        ESP_OK,
        telemetry_enqueue(
            TELEMETRY_SOURCE_IMU,
            42,
            input,
            sizeof(input)));

    TEST_ASSERT_TRUE(
        xQueueReceive(telemetry_queue_get(), &message, 0) == pdTRUE);
    TEST_ASSERT_EQUAL(TELEMETRY_SOURCE_IMU, message.source);
    TEST_ASSERT_EQUAL_UINT32(42, message.sequence);
    TEST_ASSERT_EQUAL_UINT16(sizeof(input), message.payload_len);
    TEST_ASSERT_TRUE(message.timestamp_ms > 0);
    TEST_ASSERT_EQUAL_MEMORY(input, message.payload, sizeof(input));
}

TEST_CASE("telemetry_enqueue accepts the maximum payload", "[telemetry]")
{
    uint8_t input[TELEMETRY_MAX_PAYLOAD];
    telemetry_message_t message = {0};

    for (size_t index = 0; index < sizeof(input); index++) {
        input[index] = (uint8_t)(index & UINT8_MAX);
    }

    TEST_ASSERT_EQUAL(
        ESP_OK,
        telemetry_enqueue(
            TELEMETRY_SOURCE_TOF,
            99,
            input,
            sizeof(input)));

    TEST_ASSERT_TRUE(
        xQueueReceive(telemetry_queue_get(), &message, 0) == pdTRUE);
    TEST_ASSERT_EQUAL_UINT16(TELEMETRY_MAX_PAYLOAD, message.payload_len);
    TEST_ASSERT_EQUAL_MEMORY(input, message.payload, sizeof(input));
}

TEST_CASE("telemetry_enqueue rejects an oversized payload", "[telemetry]")
{
    uint8_t input[TELEMETRY_MAX_PAYLOAD + 1] = {0};

    TEST_ASSERT_EQUAL(
        ESP_ERR_INVALID_ARG,
        telemetry_enqueue(
            TELEMETRY_SOURCE_RADAR,
            1,
            input,
            sizeof(input)));
    TEST_ASSERT_EQUAL_UINT32(0, uxQueueMessagesWaiting(telemetry_queue_get()));
}

TEST_CASE("telemetry_enqueue rejects NULL data with nonzero length", "[telemetry]")
{
    TEST_ASSERT_EQUAL(
        ESP_ERR_INVALID_ARG,
        telemetry_enqueue(
            TELEMETRY_SOURCE_RADAR,
            2,
            NULL,
            1));
    TEST_ASSERT_EQUAL_UINT32(0, uxQueueMessagesWaiting(telemetry_queue_get()));
}

TEST_CASE("telemetry_enqueue accepts an empty payload", "[telemetry]")
{
    telemetry_message_t message = {0};

    TEST_ASSERT_EQUAL(
        ESP_OK,
        telemetry_enqueue(
            TELEMETRY_SOURCE_HEALTH,
            3,
            NULL,
            0));
    TEST_ASSERT_TRUE(
        xQueueReceive(telemetry_queue_get(), &message, 0) == pdTRUE);
    TEST_ASSERT_EQUAL_UINT16(0, message.payload_len);
}

TEST_CASE("telemetry_enqueue rejects an uninitialized queue", "[telemetry]")
{
    const uint8_t input = 1;

    telemetry_queue_deinit();

    TEST_ASSERT_EQUAL(
        ESP_ERR_INVALID_STATE,
        telemetry_enqueue(
            TELEMETRY_SOURCE_LIGHT,
            4,
            &input,
            sizeof(input)));
}

TEST_CASE("telemetry_enqueue drops without blocking when queue is full", "[telemetry]")
{
    const uint8_t input = 7;

    for (uint32_t sequence = 0; sequence < TELEMETRY_QUEUE_LENGTH; sequence++) {
        TEST_ASSERT_EQUAL(
            ESP_OK,
            telemetry_enqueue(
                TELEMETRY_SOURCE_LIGHT,
                sequence,
                &input,
                sizeof(input)));
    }

    TEST_ASSERT_EQUAL(
        ESP_FAIL,
        telemetry_enqueue(
            TELEMETRY_SOURCE_LIGHT,
            TELEMETRY_QUEUE_LENGTH,
            &input,
            sizeof(input)));
    TEST_ASSERT_EQUAL_UINT32(
        TELEMETRY_QUEUE_LENGTH,
        uxQueueMessagesWaiting(telemetry_queue_get()));

    drain_queue();
}