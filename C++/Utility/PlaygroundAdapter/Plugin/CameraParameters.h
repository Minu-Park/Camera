#pragma once

/**
 * @file CameraParameters.h
 * @brief Maps GenApi remote-node features to Plugin SDK parameter declarations.
 *
 * The functions observe nodes only; callers run them under the owning camera
 * feature locks (Camera::accessFeatures). No node pointer may be retained
 * after the locked call returns, so descriptions copy every fact they need.
 */

#include <Playground/DevicePlugin.h>

#include <GenApi/GenApi.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace CameraParameters {

using playground::Parameter;
using playground::ParameterValue;
using playground::ParameterEditor;
using playground::ParameterLevel;
using playground::ParameterType;

/** @brief One described remote feature: its SDK declaration and whether it is a command. */
struct DescribedParameter
{
    Parameter parameter;
    bool command = false;
};

[[nodiscard]] inline bool supported(GenApi::INode* node) noexcept
{
    switch (node->GetPrincipalInterfaceType()) {
    case GenApi::intfIInteger: case GenApi::intfIFloat: case GenApi::intfIBoolean:
    case GenApi::intfIString: case GenApi::intfIEnumeration: case GenApi::intfICommand: return true;
    default: return false;
    }
}

/**
 * @brief Mirrors the retired user widget's feature-tree eligibility.
 * @note Availability is a capability state, not a visibility state. A write-only
 *       non-Command feature and a feature under Events Generation stay hidden;
 *       an unavailable direct parent category hides the feature.
 */
[[nodiscard]] inline bool userFacing(GenApi::INode* node)
{
    const auto type = node->GetPrincipalInterfaceType();
    if (type != GenApi::intfIInteger && type != GenApi::intfIFloat
        && type != GenApi::intfIBoolean && type != GenApi::intfIString
        && type != GenApi::intfIEnumeration && type != GenApi::intfICommand)
        return false;
    if (node->GetAccessMode() == GenApi::WO && type != GenApi::intfICommand) return false;
    GenApi::NodeList_t parents;
    node->GetParents(parents);
    for (auto* parent : parents) {
        if (parent->GetPrincipalInterfaceType() != GenApi::intfICategory) continue;
        if (std::string(parent->GetName().c_str()) == "Root") continue;
        if (!GenApi::IsAvailable(parent)) continue;
        GenApi::NodeList_t grandparents;
        parent->GetParents(grandparents);
        if (!grandparents.empty()
            && std::string(grandparents.front()->GetDisplayName().c_str()) == "Events Generation")
            continue;
        return true;
    }
    return false;
}

namespace detail {

inline constexpr std::size_t categoryDepthLimit = 8;
inline constexpr std::size_t categorySegmentLimit = 96;

/** @brief Copies a GenApi display name within the segment bound. */
inline std::string boundedText(const GenICam::gcstring& value)
{
    std::string text(value.c_str());
    if (text.size() > categorySegmentLimit) text.resize(categorySegmentLimit);
    return text;
}

/** @brief Walks the category ancestry once; reports the group and every category name seen. */
inline void fillGroup(GenApi::INode* node, Parameter& parameter)
{
    GenApi::INode* current = node;
    std::set<GenApi::INode*> visited;
    std::vector<std::string> reversed;
    for (int depth = 0; depth < 32; ++depth) {
        GenApi::NodeList_t parents;
        current->GetParents(parents);
        GenApi::INode* category = nullptr;
        for (auto* parent : parents) {
            if (parent->GetPrincipalInterfaceType() == GenApi::intfICategory) {
                category = parent;
                break;
            }
        }
        if (!category || !visited.insert(category).second) break;
        const std::string name = category->GetName().c_str();
        if (name == "Root") break;
        if (name == "TransportLayerControl") parameter.shared = true;
        auto segment = boundedText(category->GetDisplayName());
        if (segment.empty()) segment = boundedText(category->GetName());
        if (!segment.empty()) reversed.push_back(std::move(segment));
        current = category;
    }
    std::reverse(reversed.begin(), reversed.end());
    if (reversed.size() > categoryDepthLimit) reversed.resize(categoryDepthLimit);
    parameter.group = std::move(reversed);
}

[[nodiscard]] inline ParameterEditor editorOf(GenApi::INode* node, const ParameterType type)
{
    if (type == ParameterType::Text) return ParameterEditor::Text;
    if (type == ParameterType::Integer) {
        switch (GenApi::CIntegerPtr(node)->GetRepresentation()) {
        case GenApi::Logarithmic: return ParameterEditor::Slider;
        case GenApi::HexNumber:
        case GenApi::IPV4Address:
        case GenApi::MACAddress: return ParameterEditor::Text;
        default: return ParameterEditor::Automatic;
        }
    }
    if (type == ParameterType::Real) {
        switch (GenApi::CFloatPtr(node)->GetRepresentation()) {
        case GenApi::Logarithmic: return ParameterEditor::Slider;
        case GenApi::HexNumber:
        case GenApi::IPV4Address:
        case GenApi::MACAddress: return ParameterEditor::Text;
        default: return ParameterEditor::Automatic;
        }
    }
    return ParameterEditor::Automatic;
}

/** @brief Collects the direct selecting feature names of one node. */
inline std::vector<std::string> selectingFeatures(GenApi::INode* node)
{
    std::set<std::string> names;
    GenApi::CSelectorPtr selector(node);
    if (selector) {
        GenApi::FeatureList_t selecting;
        selector->GetSelectingFeatures(selecting);
        for (const auto feature : selecting) {
            if (auto* selectingNode = feature->GetNode())
                names.insert(selectingNode->GetName().c_str());
        }
    }
    return {names.begin(), names.end()};
}

} // namespace detail

/** @brief Describes one supported node, or nothing for an unsupported principal type. */
[[nodiscard]] inline std::optional<DescribedParameter> describe(GenApi::INode* node)
{
    DescribedParameter described;
    Parameter& parameter = described.parameter;
    switch (node->GetPrincipalInterfaceType()) {
    case GenApi::intfIInteger: parameter.type = ParameterType::Integer; break;
    case GenApi::intfIFloat: parameter.type = ParameterType::Real; break;
    case GenApi::intfIBoolean: parameter.type = ParameterType::Boolean; break;
    case GenApi::intfIString: parameter.type = ParameterType::Text; break;
    case GenApi::intfIEnumeration: parameter.type = ParameterType::Choice; break;
    case GenApi::intfICommand: described.command = true; break;
    default: return std::nullopt;
    }
    detail::fillGroup(node, parameter);
    parameter.name = node->GetName().c_str();
    parameter.displayName = node->GetDisplayName().c_str();
    parameter.description = node->GetDescription().c_str();
    if (parameter.type == ParameterType::Integer || parameter.type == ParameterType::Real) {
        try {
            parameter.unit = parameter.type == ParameterType::Integer
                ? GenApi::CIntegerPtr(node)->GetUnit().c_str()
                : GenApi::CFloatPtr(node)->GetUnit().c_str();
        } catch (...) {
            parameter.unit.clear();
        }
    }
    switch (node->GetVisibility()) {
    case GenApi::Expert: parameter.level = ParameterLevel::Advanced; break;
    case GenApi::Guru: parameter.level = ParameterLevel::Expert; break;
    case GenApi::Invisible: parameter.level = ParameterLevel::Hidden; break;
    default: parameter.level = ParameterLevel::Basic; break;
    }
    if (!userFacing(node)) parameter.level = ParameterLevel::Hidden;
    parameter.editor = detail::editorOf(node, parameter.type);
    parameter.selectors = detail::selectingFeatures(node);
    return described;
}

/** @brief Reads the current value of a readable node; throws on a non-finite real. */
[[nodiscard]] inline std::optional<ParameterValue> readValue(GenApi::INode* node)
{
    if (!GenApi::IsReadable(node)) return std::nullopt;
    switch (node->GetPrincipalInterfaceType()) {
    case GenApi::intfIInteger: return ParameterValue(std::int64_t(GenApi::CIntegerPtr(node)->GetValue()));
    case GenApi::intfIFloat: {
        const auto value = GenApi::CFloatPtr(node)->GetValue();
        if (!std::isfinite(value)) throw std::runtime_error("The SDK returned a non-finite parameter value.");
        return ParameterValue(value);
    }
    case GenApi::intfIBoolean: return ParameterValue(GenApi::CBooleanPtr(node)->GetValue());
    case GenApi::intfIString: {
        const auto value = GenApi::CStringPtr(node)->GetValue();
        return ParameterValue(std::string(value.c_str(), value.length()));
    }
    case GenApi::intfIEnumeration:
        return ParameterValue(std::string(GenApi::CEnumerationPtr(node)->ToString().c_str()));
    default: return std::nullopt;
    }
}

/** @brief Writes one value to a node of the matching principal type. Throws on a type mismatch. */
inline void writeValue(GenApi::INode* node, const ParameterValue& value)
{
    switch (node->GetPrincipalInterfaceType()) {
    case GenApi::intfIInteger: GenApi::CIntegerPtr(node)->SetValue(std::get<std::int64_t>(value)); break;
    case GenApi::intfIFloat: GenApi::CFloatPtr(node)->SetValue(std::get<double>(value)); break;
    case GenApi::intfIBoolean: GenApi::CBooleanPtr(node)->SetValue(std::get<bool>(value)); break;
    case GenApi::intfIString: {
        const auto& text = std::get<std::string>(value);
        GenApi::CStringPtr(node)->SetValue(GenICam::gcstring(text.data(), text.size()));
        break;
    }
    case GenApi::intfIEnumeration: {
        const auto& text = std::get<std::string>(value);
        GenApi::CEnumerationPtr(node)->FromString(GenICam::gcstring(text.data(), text.size()));
        break;
    }
    default: throw std::runtime_error("This feature cannot be written as a value.");
    }
}

} // namespace CameraParameters
