#pragma once
#include "FormTransport.h"
#include <string>
#include <utility>

void SaveFormTransportMap(const std::string& path, const FormTransportMap& map);
FormTransportMap LoadFormTransportMap(const std::string& path, size_t expectedCount = 0,
                                      size_t formCount = FormTransportLimits::MaxForms);
// Adds selected forward and inverse maps to an existing exported library.
// Payload files publish first under content-derived names, manifest atomically last.
std::vector<FormTransportMap>
RefineExportedForms(const std::string& manifest,
                    const std::vector<std::pair<std::string, std::string>>& pairs,
                    const FormTransportSettings& settings = {});
