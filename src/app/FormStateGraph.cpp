#include "FormStateGraph.h"
#include "imgui.h"
#include <algorithm>
#include <cmath>

void DrawFormStateGraph(FormStateMachine& graph, const std::vector<std::string>& names,
                        size_t active, float defaultDuration,
                        const std::function<void(size_t)>& preview) {
    static int from = 0, to = 1, selected = -1;
    from = std::clamp(from, 0, int(names.size()) - 1);
    to = std::clamp(to, 0, int(names.size()) - 1);
    if (!graph.enabled) {
        graph.enabled = true;
        graph.initial = names.front();
    }
    if (graph.positions.empty())
        for (size_t i = 0; i < names.size(); ++i)
            graph.positions.emplace_back(20 + float(i % 3) * 170, 24 + float(i / 3) * 100);
    ImGui::Checkbox("Any form can follow any form", &graph.allowAny);
    ImGui::SetItemTooltip("Turn off to allow only the arrows below. Arrows override the default duration.");
    ImGui::SetNextItemWidth(180);
    if (ImGui::BeginCombo("Initial form", graph.initial.c_str())) {
        for (const auto& name : names)
            if (ImGui::Selectable(name.c_str(), graph.initial == name)) graph.initial = name;
        ImGui::EndCombo();
    }
    if (ImGui::BeginChild("State graph", ImVec2(0, 260), true, ImGuiWindowFlags_HorizontalScrollbar)) {
        const auto origin = ImGui::GetCursorScreenPos();
        auto* draw = ImGui::GetWindowDrawList();
        glm::vec2 extent(510, 220);
        for (auto p : graph.positions) extent = glm::max(extent, p + glm::vec2(155, 65));
        for (size_t e = 0; e < graph.transitions.size(); ++e) {
            const auto& edge = graph.transitions[e];
            auto a = graph.positions[FindForm(names, edge.from)] + glm::vec2(65, 20);
            auto b = graph.positions[FindForm(names, edge.to)] + glm::vec2(65, 20);
            auto delta = b - a;
            float length = glm::length(delta);
            if (length < 1) continue;
            auto direction = delta / length;
            glm::vec2 normal(-direction.y, direction.x);
            // Parallel reverse arrows stay distinct; intersect the node rectangle.
            float inset = std::min(66.f / std::max(std::abs(direction.x), .001f),
                                   21.f / std::max(std::abs(direction.y), .001f));
            a += direction * inset + normal * 5.f;
            b -= direction * inset - normal * 5.f;
            const auto point = [&](glm::vec2 p) { return ImVec2(origin.x + p.x, origin.y + p.y); };
            const auto color = ImGui::GetColorU32(int(e) == selected ? ImGuiCol_SliderGrabActive : ImGuiCol_TextDisabled);
            const auto bend = normal * (length > 220 ? 60.f : 0.f);
            const auto c1 = a + direction * (length * .25f) + bend;
            const auto c2 = b - direction * (length * .25f) + bend;
            draw->AddBezierCubic(point(a), point(c1), point(c2), point(b), color, 2);
            const auto tangent = glm::normalize(b - c2);
            const glm::vec2 tipNormal(-tangent.y, tangent.x);
            draw->AddTriangleFilled(point(b), point(b - tangent * 9.f + tipNormal * 4.f),
                                    point(b - tangent * 9.f - tipNormal * 4.f), color);
        }
        for (size_t i = 0; i < names.size(); ++i) {
            auto& p = graph.positions[i];
            ImGui::SetCursorScreenPos(ImVec2(origin.x + p.x, origin.y + p.y));
            ImGui::PushID(int(i));
            if (i == active) ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive));
            const std::string label = names[i] + (names[i] == graph.initial ? " *" : "");
            if (ImGui::Button(label.c_str(), ImVec2(130, 40))) to = int(i);
            if (ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(0)) preview(i);
            if (ImGui::IsItemActive() && ImGui::IsMouseDragging(0)) {
                auto movement = ImGui::GetIO().MouseDelta;
                p = glm::clamp(p + glm::vec2(movement.x, movement.y), glm::vec2(0), glm::vec2(100000));
            }
            ImGui::SetItemTooltip("%s%s\nDrag to arrange. Double-click to preview.", names[i].c_str(),
                                  names[i] == graph.initial ? " (initial form)" : "");
            if (i == active) ImGui::PopStyleColor();
            ImGui::PopID();
        }
        ImGui::SetCursorScreenPos(origin);
        ImGui::Dummy(ImVec2(extent.x, extent.y));
    }
    ImGui::EndChild();
    auto choose = [&](const char* label, int& index) {
        ImGui::SetNextItemWidth(135);
        if (ImGui::BeginCombo(label, names[index].c_str())) {
            for (size_t i = 0; i < names.size(); ++i)
                if (ImGui::Selectable(names[i].c_str(), int(i) == index)) index = int(i);
            ImGui::EndCombo();
        }
    };
    const bool wide = ImGui::GetContentRegionAvail().x >= 370;
    choose("From", from); if (wide) ImGui::SameLine(); choose("To", to);
    ImGui::BeginDisabled(from == to);
    if (ImGui::Button("Add arrow")) {
        selected = -1;
        for (size_t i = 0; i < graph.transitions.size(); ++i)
            if (graph.transitions[i].from == names[from] && graph.transitions[i].to == names[to]) selected = int(i);
        if (selected < 0) {
            selected = int(graph.transitions.size());
            graph.transitions.push_back({names[from], names[to], defaultDuration});
        }
    }
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (ImGui::Button("Preview target")) preview(size_t(to));
    if (!graph.transitions.empty() && ImGui::BeginTable("Transitions", 3,
                          ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_ScrollY, ImVec2(0, 120))) {
        ImGui::TableSetupColumn("Transition", ImGuiTableColumnFlags_WidthStretch);
        ImGui::TableSetupColumn("Seconds", ImGuiTableColumnFlags_WidthFixed, 90);
        ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, 60);
        for (size_t i = 0; i < graph.transitions.size(); ++i) {
            auto& edge = graph.transitions[i];
            ImGui::PushID(int(i)); ImGui::TableNextRow(); ImGui::TableNextColumn();
            if (ImGui::Selectable((edge.from + " -> " + edge.to).c_str(), selected == int(i))) selected = int(i);
            ImGui::TableNextColumn(); ImGui::SetNextItemWidth(-1);
            ImGui::DragFloat("##Seconds", &edge.duration, .05f, .01f, 3600, "%.2f s", ImGuiSliderFlags_AlwaysClamp);
            ImGui::TableNextColumn();
            bool remove = ImGui::SmallButton("Remove");
            ImGui::PopID();
            if (remove) { graph.transitions.erase(graph.transitions.begin() + i); selected = -1; break; }
        }
        ImGui::EndTable();
    }
}
