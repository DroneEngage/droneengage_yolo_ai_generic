#ifndef PERCEIVE_CAPABILITIES_H
#define PERCEIVE_CAPABILITIES_H

/**
 * @brief The "perceive" capability advert (de.cap/1) of de_perceive,
 * built as a pure function so it can be validated against
 * de_common's capValidateAdvert in a unit test.
 *
 * The advert carries the per-camera perception record
 * {backend, classes[], cam_id, fps, hfov, detecting, active_classes[],
 * min_conf} as declared state defaults; the same payload is republished
 * as live state. It replaces the legacy AI_Recognition_STATUS
 * class-list reply.
 *
 * MP-0215: the actions configure/restore are the runtime perception
 * override a mission's `perceive` step (CAPABILITY_INVOKE) or the
 * operator panel (Sync_EventFire command) issues.
 */

#include <cmath>
#include <string>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_common/de_databus/cap_schema.hpp"
#include "thermal_governor.hpp"

namespace de
{
namespace perceive
{

/**
 * @brief The de.cap namespace of a perceive advert: one per cam_id, so
 * several perceivers on one unit (e.g. RGB de_perceive + thermal
 * de_ir_camera) each own a namespace. "perceive_" + the cam_id
 * lower-cased with every char outside [a-z0-9_] mapped to '_' (the
 * de.cap name grammar has no '.'), capped at CAP_NAME_MAX_LEN. An empty
 * cam_id gives the bare "perceive".
 */
inline std::string perceiveNamespace (const std::string& cam_id)
{
  std::string ns = "perceive";
  if (cam_id.empty()) return ns;
  ns += '_';
  for (const char c : cam_id)
  {
    if (ns.size() >= CAP_NAME_MAX_LEN) break;
    const char l = (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
    const bool ok = (l >= 'a' && l <= 'z') || (l >= '0' && l <= '9') || l == '_';
    ns += ok ? l : '_';
  }
  return ns;
}

inline nlohmann::json buildPerceiveAdvert (
    const std::string& module,
    const std::string& version,
    const std::string& backend,
    const std::string& cam_id,
    const std::vector<std::string>& classes,
    const double fps,
    const double hfov,
    const bool detecting,
    const double min_conf,
    const int frame_stride = 0,
    const bool thermal_enabled = false,
    const int thermal_pause_from = THERMAL_LEVEL_CRITICAL)
{
  using Json_de = nlohmann::json;

  const Json_de advert = Json_de::object(
      {{"schema", "de.cap/1"},
       {"ns", perceiveNamespace(cam_id)},
       {"module", module},
       {"ver", version},
       // AN-0202: the thermal governor's fact. Declared on every
       // platform so the schema is the same on Linux and Android -
       // a build with no thermal source simply never fires it.
       {"events",
        Json_de::object(
            {{"degraded",
              Json_de::object(
                  {{"desc", "perceiver running degraded: fired once on every "
                            "thermal step (the governor raises frame_stride, "
                            "then pauses at its pause threshold); level 0 + "
                            "paused false marks a "
                            "full recovery"},
                   {"payload",
                    Json_de::object(
                        {{"reason",
                          Json_de::object(
                              {{"type", "string"},
                               {"desc", "degradation cause; \"thermal\" from the governor"}})},
                         {"level",
                          Json_de::object(
                              {{"type", "int"},
                               {"desc", "device thermal status at the step (AThermal scale 0-6)"}})},
                         {"stride",
                          Json_de::object(
                              {{"type", "int"},
                               {"desc", "the applied frame_stride after the step"}})},
                         {"paused",
                          Json_de::object(
                              {{"type", "bool"},
                               {"desc", "detection held by the governor (critical heat)"}})}})}})}})},
       {"actions",
        Json_de::object(
            {{"configure",
              Json_de::object(
                  {{"desc", "apply a runtime perception override: restrict the "
                            "reported classes to the given labels, optionally "
                            "set the confidence gate, and optionally pause or "
                            "resume detection with detecting. Without detecting, "
                            "an empty classes list pauses reporting (perceive "
                            "nothing). thermal_enabled and thermal_pause_from "
                            "tune the thermal governor without a restart "
                            "(DE-0278, GL-0495)"},
                   {"params",
                    Json_de::object(
                        {{"classes",
                          Json_de::object(
                              {{"type", "array"},
                               {"items", Json_de::object({{"type", "string"}})},
                               {"optional", true},
                               {"desc", "class labels to report; empty = perceive nothing. "
                                        "Optional so a thermal-only or detecting-only "
                                        "configure can pass schema validation; the handler "
                                        "refuses a configure with no effective field"}})},
                         {"min_conf",
                          Json_de::object(
                              {{"type", "number"},
                               {"min", 0.0},
                               {"max", 1.0},
                               {"optional", true},
                               {"desc", "track confidence gate; absent keeps the current value"}})},
                         {"detecting",
                          Json_de::object(
                              {{"type", "bool"},
                               {"optional", true},
                               {"desc", "detection on/off without changing the class "
                                        "selection; absent keeps the legacy classes "
                                        "behavior (empty classes pause, non-empty "
                                        "classes resume)"}})},
                         {"thermal_enabled",
                          Json_de::object(
                              {{"type", "bool"},
                               {"optional", true},
                               {"desc", "thermal governor on/off at run time; absent keeps "
                                        "the current value. Off releases the governor's "
                                        "detection hold and restores the base frame_stride"}})},
                         {"thermal_pause_from",
                          Json_de::object(
                              {{"type", "int"},
                               {"optional", true},
                               {"desc", "first thermal status that pauses detection: 4..6, "
                                        "or 7 = never pause. Lower critical-or-hotter "
                                        "statuses use frame_stride x4. Values outside "
                                        "4..7 are clamped, not refused, so the schema "
                                        "deliberately carries no min/max"}})},
                         {"cam",
                          Json_de::object(
                              {{"type", "string"},
                               {"optional", true},
                               {"desc", "cam_id routing hint; must match this perceiver when present"}})}})},
                   {"timeout_s", 10}})},
             {"restore",
              Json_de::object(
                  {{"desc", "restore the unit default: the configured class "
                            "list, confidence gate and startup detecting state; "
                            "clears the saved runtime state"},
                   {"params",
                    Json_de::object(
                        {{"cam",
                          Json_de::object(
                              {{"type", "string"},
                               {"optional", true},
                               {"desc", "cam_id routing hint; must match this perceiver when present"}})}})},
                   {"timeout_s", 10}})}})},
       {"state",
        Json_de::object(
            {{"cam_id",
              Json_de::object(
                  {{"type", "string"},
                   {"default", cam_id},
                   {"desc", "cam_id the published observations come from"}})},
             {"backend",
              Json_de::object(
                  {{"type", "string"},
                   {"default", backend},
                   {"desc", "inference backend (onnx, ...)"}})},
             {"classes",
              Json_de::object(
                  {{"type", "array"},
                   {"items", Json_de::object({{"type", "string"}})},
                   {"default", classes},
                   {"desc", "class labels this perceiver can report (obs cls)"}})},
             {"detecting",
              Json_de::object(
                  {{"type", "bool"},
                   {"default", detecting},
                   {"desc", "detection currently applied"}})},
             {"active_classes",
              Json_de::object(
                  {{"type", "array"},
                   {"items", Json_de::object({{"type", "string"}})},
                   {"default", Json_de::array()},
                   {"desc", "the configured class filter; empty = every advertised class"}})},
             {"min_conf",
              Json_de::object(
                  {{"type", "number"},
                   {"min", 0.0},
                   {"max", 1.0},
                   {"default", min_conf},
                   {"desc", "the active track confidence gate"}})},
             {"frame_stride",
              Json_de::object(
                  {{"type", "int"},
                   {"min", 0},
                   {"default", frame_stride},
                   {"desc", "captured frames skipped per processed frame; "
                            "the thermal governor raises it when the unit heats, "
                            "0 = unknown"}})},
             {"thermal_status",
              Json_de::object(
                  {{"type", "int"},
                   {"min", -1},
                   {"default", -1},
                   {"desc", "device thermal status on the AThermal scale 0-6; "
                            "-1 = no thermal source on this unit"}})},
             {"thermal_enabled",
              Json_de::object(
                  {{"type", "bool"},
                   {"default", thermal_enabled},
                   {"desc", "thermal governor enabled; DE-0278 - toggled at run "
                            "time by perceive.configure's thermal_enabled param"}})},
             {"thermal_pause_from",
              Json_de::object(
                  {{"type", "int"},
                   {"min", THERMAL_LEVEL_CRITICAL},
                   {"max", THERMAL_PAUSE_NEVER},
                   {"default", thermal_pause_from},
                   {"desc", "first thermal status that pauses detection: 4..6, "
                            "or 7 = never pause"}})},
             {"thermal_paused",
              Json_de::object(
                  {{"type", "bool"},
                   {"default", false},
                   {"desc", "the governor holds detection (critical heat); "
                            "the reason the eye stays grey"}})},
             {"fps",
              Json_de::object(
                  {{"type", "number"},
                   {"min", 0.0},
                   {"default", fps},
                   {"desc", "processed frames per second; 0 = unknown"}})},
             {"hfov",
              Json_de::object(
                  {{"type", "number"},
                   {"min", 0.0},
                   {"default", hfov},
                   {"desc", "horizontal field of view in degrees; 0 = unknown"}})}})}});

  return advert;
}

/**
 * @brief The matching live-state payload for publishState(perceiveNamespace(cam_id), ...).
 */
inline nlohmann::json perceiveStatePayload (
    const std::string& cam_id,
    const std::string& backend,
    const std::vector<std::string>& classes,
    const double fps,
    const double hfov,
    const bool detecting,
    const std::vector<std::string>& active_classes,
    const double min_conf,
    const int frame_stride = 0,
    const int thermal_status = -1,
    const bool thermal_enabled = false,
    const bool thermal_paused = false,
    const int thermal_pause_from = THERMAL_LEVEL_CRITICAL)
{
  return nlohmann::json::object(
      {{"cam_id", cam_id},
       {"backend", backend},
       {"classes", classes},
       {"detecting", detecting},
       {"active_classes", active_classes},
       {"min_conf", min_conf},
       {"frame_stride", frame_stride},
       {"thermal_status", thermal_status},
       {"thermal_enabled", thermal_enabled},
       {"thermal_paused", thermal_paused},
       {"thermal_pause_from", thermal_pause_from},
       {"fps", fps},
       {"hfov", hfov}});
}

/**
 * @brief MP-0215: a perceive.configure min_conf must be a finite value in
 *        [0,1] on every path (the invoke path is schema-checked, the
 *        Sync_EventFire path is raw).
 */
inline bool perceiveMinConfValid (const double min_conf)
{
  return std::isfinite(min_conf) && min_conf >= 0.0 && min_conf <= 1.0;
}

/**
 * @brief map class labels to model indices (MP-0215: the wire speaks
 *        labels, backends filter by index). Pure so the unit test can
 *        run it without a backend.
 * @return false (+err naming the label) when a label is not in class_names
 */
inline bool perceiveLabelsToIndices (
    const nlohmann::json& labels,
    const std::vector<std::string>& class_names,
    nlohmann::json& indices,
    std::string& err)
{
  indices = nlohmann::json::array();
  if (!labels.is_array())
  {
    err = "classes must be an array";
    return false;
  }
  for (const nlohmann::json& label : labels)
  {
    if (!label.is_string())
    {
      err = "classes entries must be strings";
      return false;
    }
    const std::string name = label.get<std::string>();
    size_t index = class_names.size();
    for (size_t i = 0; i < class_names.size(); ++i)
    {
      if (class_names[i] == name) { index = i; break; }
    }
    if (index == class_names.size())
    {
      err = "unknown class '" + name + "'";
      return false;
    }
    indices.push_back(index);
  }
  return true;
}

/**
 * @brief GL-0494: the start-up class list (config auto_enable_classes).
 *        Unlike perceiveLabelsToIndices it never fails: an unknown or
 *        non-string entry is skipped and named in skipped, so a typo in
 *        the config does not stop the module. A label given twice is
 *        kept once. An empty result means every class.
 */
inline void perceiveDefaultClasses (
    const nlohmann::json& labels,
    const std::vector<std::string>& class_names,
    nlohmann::json& indices,
    std::vector<std::string>& accepted,
    std::vector<std::string>& skipped)
{
  indices = nlohmann::json::array();
  accepted.clear();
  skipped.clear();
  if (!labels.is_array()) return;
  for (const nlohmann::json& label : labels)
  {
    if (!label.is_string())
    {
      skipped.push_back(label.dump());
      continue;
    }
    const std::string name = label.get<std::string>();
    size_t index = class_names.size();
    for (size_t i = 0; i < class_names.size(); ++i)
    {
      if (class_names[i] == name) { index = i; break; }
    }
    if (index == class_names.size())
    {
      skipped.push_back(name);
      continue;
    }
    bool seen = false;
    for (const std::string& a : accepted)
    {
      if (a == name) { seen = true; break; }
    }
    if (seen) continue;
    accepted.push_back(name);
    indices.push_back(index);
  }
}

struct PerceiveSavedState
{
  bool detecting = false;
  std::vector<std::string> classes;
  nlohmann::json indices = nlohmann::json::array();
  std::vector<std::string> skipped;
};

inline std::string perceiveEncodeSavedState (
    const bool detecting,
    const std::vector<std::string>& classes,
    unsigned int& detecting_value)
{
  detecting_value = detecting ? 1u : 0u;
  return nlohmann::json(classes).dump();
}

inline bool perceiveDecodeSavedState (
    const std::string& encoded_classes,
    const unsigned int detecting_value,
    const std::vector<std::string>& class_names,
    PerceiveSavedState& state)
{
  state = PerceiveSavedState();
  if (detecting_value > 1) return false;

  nlohmann::json labels;
  try
  {
    labels = nlohmann::json::parse(encoded_classes);
  }
  catch (const nlohmann::json::exception&)
  {
    return false;
  }
  if (!labels.is_array()) return false;

  state.detecting = (detecting_value == 1);
  perceiveDefaultClasses(labels, class_names, state.indices, state.classes, state.skipped);
  return true;
}

}
}

#endif
