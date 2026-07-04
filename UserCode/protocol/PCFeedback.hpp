/**
 * @file    PCFeedback.hpp
 * @author  syhanjin
 * @date    2026-05-08
 */
#pragma once

#include "PCProtocol.hpp"

namespace Protocol::Feedback
{

void registerProtocol(PCProtocol* protocol);
void startTask();
void sendImmediateActionState(uint16_t action_state_table);

} // namespace Protocol::Feedback
