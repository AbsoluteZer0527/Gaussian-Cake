#pragma once
#include "FormLibrary.h"
#include <functional>

// Compact graph editing in the existing ImGui visual language.
void DrawFormStateGraph(FormStateMachine& graph, const std::vector<std::string>& names,
                        size_t active, float defaultDuration,
                        const std::function<void(size_t)>& preview);
