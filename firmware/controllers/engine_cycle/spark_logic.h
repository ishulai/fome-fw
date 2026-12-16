/*
 * @file spark_logic.h
 *
 * @date Sep 15, 2016
 * @author Andrey Belomutskiy, (c) 2012-2020
 */

#pragma once

void onTriggerEventSparkLogic(const EnginePhaseInfo& phase);
int getNumberOfSparks(ignition_mode_e mode);
percent_t getCoilDutyCycle(float rpm);
void initializeIgnitionActions();

union IgnitionContext {
	constexpr IgnitionContext() {
		// First, initialize all bits to a preditable state
		_pad = nullptr;

		// Then initialize real values
		outputsMask = 0;
		eventIndex = 0xF;
		generation = 0;
		isOverdwellProtect = false;
		isExtraSpark = false;
	}

	struct {
		uint16_t outputsMask : 12;
		uint8_t eventIndex : 4;

		// The callback carries a value, never a pointer to a mutable plan.
		uint16_t generation : 14;

		bool isOverdwellProtect : 1;

		// This is one of multispark's extra sparks, charged for the multispark dwell rather than the main dwell
		bool isExtraSpark : 1;
	};
	void* _pad;
};

static_assert(sizeof(IgnitionContext) <= sizeof(void*));

void turnSparkPinHigh(IgnitionContext ctx);
void fireSparkAndPrepareNextSchedule(IgnitionContext ctx);
