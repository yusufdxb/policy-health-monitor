// Copyright 2026 Yusuf Guenena. MIT License.
#include "stage1.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <iterator>
#include <set>
#include <sstream>
#include <cstring>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "phm_core/format.hpp"
#include "phm_core/npy.hpp"
#include "phm_core/numerics.hpp"
#include "phm_core/numpy_random.hpp"

namespace phm_stage1
{

namespace fs = std::filesystem;
namespace npy = phm_core::npy;
using phm_bench::kJoints;
using phm_bench::kTick;
using phm_core::Matrix;

namespace
{

constexpr double kMaxTiltDeg = 25.0;
constexpr double kMaxMissing = 0.01;
// Physics that a wrong sign, unit or column breaks. The factors are least-squares
// slopes, 1 when right. In brackets: the 16 development recordings of October.
constexpr double kSlopeLow = 0.7;          // joint speed 0.91 to 0.97, body rate 1.00 to 1.14
constexpr double kSlopeHigh = 1.4;
constexpr double kJointSlopeLow = 0.4;     // one joint while a command is given: 0.74 to 0.97
constexpr double kJointSlopeHigh = 1.6;
constexpr double kMinUpright = 0.95;       // -gravity z while standing: 0.999
constexpr double kMaxClockError = 1.0;     // s, between uptime, robot tick and `t`
// The robot and its onboard computer get power together. A robot that has been
// up much longer than the computer was not switched off.
constexpr double kMaxPowerOnGap = 120.0;   // s

struct KnownPolicy
{
  uint64_t weights;
  double latent_limit;
  const char * onnx;
  const char * onnx_data;
};
// The walking policy of the October 2026 runs, for which the latent limit 0.008572 was set.
constexpr KnownPolicy kOctoberPolicy = {
  12438601065625744303ull, 0.008572065182597335,
  "6d36796f857a490b3d446492581aa1952fa9afdb689bef88b09410db10512c32",
  "b6ec50ed6e295aecc0bb3b6d801d3a089c890af491956b1f4f1358c25079797b"};
// The simulator's policy has no files on a robot.
const std::string kNoFile(64, '0');

double number(const Meta & m, const std::string & key)
{
  std::size_t used = 0;
  double v = std::nan("");
  try {
    v = std::stod(m.at(key), &used);
  } catch (const std::exception &) {
    used = 0;
  }
  if (used == 0 || used != m.at(key).size() || !std::isfinite(v)) {
    throw std::runtime_error("metadata: " + key + " is not a number");
  }
  return v;
}
// Median over ticks of the largest joint difference. Logs of the robot come out at 3e-7. The
// check has to notice two swapped legs of a nearly symmetric stand: the smallest of
// all such swaps on the 16 October development recordings is 7e-4.
constexpr double kMaxActionError = 1e-4;

const std::vector<std::string> & day_keys()
{
  static const std::vector<std::string> k = {
    "date", "firmware"};
  return k;
}

std::string text(const char * format, double a, double b = 0.0)
{
  char out[200];
  std::snprintf(out, sizeof(out), format, a, b);
  return out;
}

uint64_t content_hash(const std::string & path)
{
  std::ifstream f(path, std::ios::binary);
  if (!f) {
    throw std::runtime_error("cannot read " + path);
  }
  uint64_t h = 1469598103934665603ull;
  for (std::istreambuf_iterator<char> it(f), end; it != end; ++it) {
    h = (h ^ static_cast<unsigned char>(*it)) * 1099511628211ull;
  }
  return h;
}

// One hash per sensor sample of a recording.
std::vector<uint64_t> sample_hashes(const std::string & path)
{
  const auto z = npy::load_npz(path);
  std::vector<uint64_t> h;
  for (const char * name : {"gyro", "q", "dq"}) {
    const auto it = z.find(name);
    if (it == z.end() || it->second.shape.size() != 2) {
      return {};
    }
    const auto v = it->second.as_doubles();
    const std::size_t cols = it->second.shape[1];
    h.resize(it->second.shape[0], 1469598103934665603ull);
    if (h.size() * cols != v.size()) {
      return {};
    }
    for (std::size_t i = 0; i < v.size(); ++i) {
      const float x = static_cast<float>(v[i]);
      uint32_t bits;
      std::memcpy(&bits, &x, sizeof(bits));
      uint64_t & r = h[i / cols];
      r = (r ^ bits) * 1099511628211ull;
      r ^= r >> 29;
    }
  }
  return h;
}

std::string day_dir(const std::string & root, const std::string & day) {return root + "/" + day;}

// Days since 1970 for YYYY-MM-DD; throws on anything else.
long day_number(const std::string & date)
{
  std::tm t{};
  int used = 0;
  if (std::sscanf(date.c_str(), "%4d-%2d-%2d%n", &t.tm_year, &t.tm_mon, &t.tm_mday, &used) != 3 ||
    used != 10 || date.size() != 10)
  {
    throw std::runtime_error("date '" + date + "' is not YYYY-MM-DD");
  }
  t.tm_year -= 1900;
  t.tm_mon -= 1;
  return static_cast<long>(timegm(&t) / 86400);
}

// Seconds since 1970 of YYYY-MM-DDTHH:MM:SSZ.
long utc_seconds(const std::string & utc)
{
  std::tm t{};
  char z = 0;
  if (std::sscanf(
      utc.c_str(), "%4d-%2d-%2dT%2d:%2d:%2d%c", &t.tm_year, &t.tm_mon, &t.tm_mday, &t.tm_hour,
      &t.tm_min, &t.tm_sec, &z) != 7 || z != 'Z' || utc.size() != 20)
  {
    throw std::runtime_error("time '" + utc + "' is not YYYY-MM-DDTHH:MM:SSZ");
  }
  t.tm_year -= 1900;
  t.tm_mon -= 1;
  return static_cast<long>(timegm(&t));
}

constexpr long kHour = 3600;
constexpr long kDaySpan = 12 * kHour;  // a day of recording takes about 2.5 h

}  // namespace

// ---------------------------------------------------------------------------
uint64_t policy_hash(const phm_bench::PolicyMlp & p)
{
  uint64_t h = 1469598103934665603ull;
  const auto add = [&h](double v) {
      const float f = static_cast<float>(v);
      uint32_t bits;
      std::memcpy(&bits, &f, sizeof(bits));
      h = (h ^ bits) * 1099511628211ull;
      h ^= h >> 29;
    };
  const auto all = [&add](const std::vector<double> & v) {
      add(static_cast<double>(v.size()));
      std::for_each(v.begin(), v.end(), add);
    };
  all(p.q0);
  all(p.scale);
  for (std::size_t i = 0; i < p.w.size(); ++i) {
    all(p.w[i].data);
    all(p.b[i]);
  }
  all(std::vector<double>(p.latent_layers.begin(), p.latent_layers.end()));
  add(p.action_head ? 1.0 : 0.0);
  return h;
}

void bind_policy(const phm_bench::PolicyMlp & policy, Plan * plan)
{
  plan->policy = policy_hash(policy);
  plan->format = kFormat;
  if (plan->policy == kOctoberPolicy.weights) {
    plan->latent_limit = kOctoberPolicy.latent_limit;
    plan->onnx = kOctoberPolicy.onnx;
    plan->onnx_data = kOctoberPolicy.onnx_data;
  } else if (plan->policy == policy_hash(phm_bench::synthetic_policy())) {
    plan->latent_limit = 0.0;
    plan->onnx = plan->onnx_data = kNoFile;
  } else {
    throw std::runtime_error(
            "policy_mlp.npz holds a policy without a derived latent limit (" +
            std::to_string(plan->policy) + "); the existing detectors cannot judge it");
  }
}

void write_plan(const std::string & root, Plan p)
{
  bind_policy(phm_bench::load_policy(root + "/policy_mlp.npz"), &p);
  const std::string path = root + "/plan.csv";
  if (fs::exists(path)) {
    throw std::runtime_error("plan.csv exists; the plan is fixed before the first recording");
  }
  if (!p.rehearsal && (p.seconds != 60.0 || p.per_cycle != 4)) {
    throw std::runtime_error(
            "a campaign has 4 recordings of 60 s per power cycle: the limits of the stop rule are "
            "counts for that schedule. Another one needs an amendment of the January plan first");
  }
  if (p.sequence.size() != 64) {
    throw std::runtime_error("the plan needs the sha256 of the command sequence file");
  }
  std::ofstream f(path);
  f << "key,value\npurpose," << (p.rehearsal ? "rehearsal" : "campaign") << "\nformat," << p.format << "\nseconds," << phm_core::fmt::repr(p.seconds) <<
    "\nrecordings_per_power_cycle," << p.per_cycle << "\nfitting_power_cycles," << kFitCycles <<
    "\nthreshold_power_cycles," << kThresholdCycles << "\nsequence_sha256," << p.sequence <<
    "\npolicy," << p.policy << "\nlatent_limit," << phm_core::fmt::repr(p.latent_limit) <<
    "\npolicy_onnx_sha256," << p.onnx << "\npolicy_data_sha256," << p.onnx_data << '\n';
  if (!f) {
    throw std::runtime_error("cannot write " + path);
  }
}

Plan read_plan(const std::string & root)
{
  const Meta m = read_day_file(root + "/plan.csv");
  const auto text_of = [&m](const std::string & key) {
      const auto it = m.find(key);
      if (it == m.end()) {
        throw std::runtime_error("plan.csv: '" + key + "' is missing");
      }
      return it->second;
    };
  if (text_of("format") != kFormat) {
    throw std::runtime_error(
            "plan.csv: recording format " + text_of("format") + ", this tool reads " + kFormat);
  }
  if (text_of("fitting_power_cycles") != std::to_string(kFitCycles) ||
    text_of("threshold_power_cycles") != std::to_string(kThresholdCycles))
  {
    throw std::runtime_error("plan.csv: not the amended schedule of 2 fitting and 3 threshold power cycles");
  }
  Plan p;
  p.sequence = text_of("sequence_sha256");
  p.seconds = std::stod(text_of("seconds"));
  p.per_cycle = std::stoul(text_of("recordings_per_power_cycle"));
  p.rehearsal = text_of("purpose") == "rehearsal";
  if (!p.rehearsal && (text_of("purpose") != "campaign" || p.seconds != 60.0 || p.per_cycle != 4)) {
    throw std::runtime_error("plan.csv: not the registered schedule");
  }
  if (!(p.seconds > 0.0) || p.per_cycle < 1 || p.sequence.size() != 64) {
    throw std::runtime_error(root + "/plan.csv: not a plan");
  }
  bind_policy(phm_bench::load_policy(root + "/policy_mlp.npz"), &p);
  if (text_of("policy") != std::to_string(p.policy)) {
    throw std::runtime_error("policy_mlp.npz is not the policy the plan was written for");
  }
  if (std::stod(text_of("latent_limit")) != p.latent_limit) {
    throw std::runtime_error("plan.csv: the latent limit is not the one derived for its policy");
  }
  if (text_of("policy_onnx_sha256") != p.onnx || text_of("policy_data_sha256") != p.onnx_data) {
    throw std::runtime_error("plan.csv: the policy files are not those of its policy");
  }
  return p;
}

std::string cycle_of(const Plan & p, std::size_t number)
{
  if (number < 1 || number > p.recordings()) {
    throw std::invalid_argument("recording number " + std::to_string(number) + " is not in the plan");
  }
  return "c" + std::to_string((number - 1) / p.per_cycle + 1);
}

bool sets_threshold(const std::string & cycle)
{
  return std::stoul(cycle.substr(1)) > kFitCycles;
}

std::string recording_name(const Plan & p, const std::string & day, std::size_t number)
{
  char n[24];
  std::snprintf(n, sizeof(n), "%02zu", number);
  return day + "_" + cycle_of(p, number) + "_r" + n + ".npz";
}

// ---------------------------------------------------------------------------
Meta parse_meta(const std::string & text)
{
  Meta m;
  std::istringstream s(text);
  for (std::string line; std::getline(s, line); ) {
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    const auto at = line.find('=');
    if (line.empty()) {
      continue;
    }
    if (at == std::string::npos || at == 0 || at + 1 == line.size() ||
      !m.emplace(line.substr(0, at), line.substr(at + 1)).second)
    {
      throw std::runtime_error("metadata: bad or repeated line '" + line + "'");
    }
  }
  return m;
}

namespace
{

Meta meta_of(const std::map<std::string, npy::Array> & z)
{
  const auto it = z.find("meta");
  if (it == z.end() || it->second.itemsize() != 1 || it->second.shape.size() != 1) {
    throw std::runtime_error("no metadata: needs a 1-D uint8 array 'meta'");
  }
  return parse_meta(std::string(it->second.bytes.begin(), it->second.bytes.end()));
}

}  // namespace

Meta read_meta(const std::string & path) {return meta_of(npy::load_npz(path));}

std::vector<std::string> check_identity(const Plan & p, const Meta & m)
{
  // An unknown format says nothing reliable about the rest.
  if (m.count("format") == 0 || m.at("format") != p.format) {
    return {"recording format " + (m.count("format") > 0 ? m.at("format") : std::string("missing")) +
      ", planned " + p.format};
  }
  std::vector<std::string> bad;
  for (const char * key : {"boot_id", "uptime_start_s", "robot_tick_start_ms", "utc_start",
      "policy_onnx_sha256", "policy_data_sha256", "controller", "config_sha256", "sequence_sha256",
      "ticks_planned"})
  {
    if (m.count(key) == 0) {
      bad.push_back(std::string("metadata: '") + key + "' is missing");
    }
  }
  if (!bad.empty()) {
    return bad;
  }
  if (m.at("policy_onnx_sha256") != p.onnx || m.at("policy_data_sha256") != p.onnx_data) {
    bad.push_back("the robot does not run the planned policy");
  }
  if (m.at("sequence_sha256") != p.sequence) {
    bad.push_back("the command sequence is not the planned one");
  }
  try {
    if (number(m, "ticks_planned") != std::round(p.seconds / kTick)) {
      bad.push_back("ticks_planned is " + m.at("ticks_planned") + text(", the plan has %.0f", p.seconds / kTick));
    }
    const double gap = number(m, "robot_tick_start_ms") / 1000.0 - number(m, "uptime_start_s");
    if (std::abs(gap) > kMaxPowerOnGap) {
      bad.push_back(
        text("not a power cycle: the robot has been up %.0f s longer than its computer", gap));
    }
  } catch (const std::exception & e) {
    bad.push_back(e.what());
  }
  return bad;
}

// ---------------------------------------------------------------------------
// ---------------------------------------------------------------------------
Matrix sequence_commands(const std::string & path)
{
  std::ifstream f(path);
  std::string line;
  std::vector<std::array<double, 4>> key;  // t, vx, vy, wz
  bool columns = false;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#') {
      continue;
    }
    if (!columns) {
      if (line.rfind("t_s,vx,vy,wz", 0) != 0) {
        throw std::runtime_error(path + ": expected columns t_s,vx,vy,wz");
      }
      columns = true;
      continue;
    }
    std::array<double, 4> k{};
    std::istringstream s(line);
    char comma = 0;
    if (!(s >> k[0] >> comma >> k[1] >> comma >> k[2] >> comma >> k[3]) ||
      (key.empty() ? k[0] != 0.0 : !(k[0] > key.back()[0])))
    {
      throw std::runtime_error(path + ": bad row '" + line + "'");
    }
    key.push_back(k);
  }
  if (key.size() < 2) {
    throw std::runtime_error(path + ": not a command sequence");
  }
  Matrix out(static_cast<std::size_t>(std::llround(key.back()[0] / kTick)), 3);
  std::size_t i = 0;
  for (std::size_t t = 0; t < out.rows; ++t) {
    const double at = static_cast<double>(t) * kTick;
    while (i + 2 < key.size() && at >= key[i + 1][0]) {
      ++i;
    }
    const double part = (at - key[i][0]) / (key[i + 1][0] - key[i][0]);
    for (std::size_t j = 0; j < 3; ++j) {
      out(t, j) = key[i][j + 1] + part * (key[i + 1][j + 1] - key[i][j + 1]);
    }
  }
  return out;
}

Footprint footprint(const Matrix & c)
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  double lo[2] = {0.0, 0.0};
  double hi[2] = {0.0, 0.0};
  Footprint f;
  for (std::size_t t = 0; t < c.rows; ++t) {
    x += kTick * (c(t, 0) * std::cos(yaw) - c(t, 1) * std::sin(yaw));
    y += kTick * (c(t, 0) * std::sin(yaw) + c(t, 1) * std::cos(yaw));
    yaw += kTick * c(t, 2);
    f.path += kTick * std::hypot(c(t, 0), c(t, 1));
    lo[0] = std::min(lo[0], x);
    hi[0] = std::max(hi[0], x);
    lo[1] = std::min(lo[1], y);
    hi[1] = std::max(hi[1], y);
  }
  f.length = hi[0] - lo[0];
  f.width = hi[1] - lo[1];
  return f;
}

// ---------------------------------------------------------------------------
// Joint speed against the change of joint position, the change of gravity against
// the body rate, the sense of a commanded turn, and gravity while standing.
std::vector<std::string> check_physics(
  const std::vector<double> & t, std::map<std::string, std::vector<double>> & v)
{
  struct Slope
  {
    double cross = 0.0;
    double power = 0.0;
    void add(double measured, double expected)
    {
      cross += measured * expected;
      power += expected * expected;
    }
    // A signal that never moved cannot be judged and is not healthy either.
    bool within(double low, double high) const
    {
      return power > 0.0 && cross / power >= low && cross / power <= high;
    }
    double value() const {return power > 0.0 ? cross / power : 0.0;}
  };
  std::array<Slope, kJoints> joint;
  Slope joints;
  std::array<Slope, 2> body;
  double turning = 0.0;
  double upright = 0.0;
  double standing = 0.0;
  const auto & cmd = v["cmd"];
  for (std::size_t i = 1; i < t.size(); ++i) {
    const double dt = t[i] - t[i - 1];
    const auto mid = [&](const char * name, std::size_t cols, std::size_t k) {
        return 0.5 * (v[name][cols * i + k] + v[name][cols * (i - 1) + k]);
      };
    const auto rate = [&](const char * name, std::size_t cols, std::size_t k) {
        return (v[name][cols * i + k] - v[name][cols * (i - 1) + k]) / dt;
      };
    const bool moving = cmd[3 * i] != 0.0 || cmd[3 * i + 1] != 0.0 || cmd[3 * i + 2] != 0.0;
    if (dt < 1.5 * kTick) {  // not over a missing tick
      for (std::size_t m = 0; m < kJoints; ++m) {
        joints.add(rate("q", kJoints, m), mid("dq", kJoints, m));
        if (moving) {
          joint[m].add(rate("q", kJoints, m), mid("dq", kJoints, m));
        }
      }
      // d(gravity)/dt = -(body rate) x gravity, first two components.
      const double wx = mid("gyro", 3, 0);
      const double wy = mid("gyro", 3, 1);
      const double wz = mid("gyro", 3, 2);
      const double gx = mid("gravity", 3, 0);
      const double gy = mid("gravity", 3, 1);
      const double gz = mid("gravity", 3, 2);
      body[1].add(rate("gravity", 3, 0) - wz * gy, -wy * gz);
      body[0].add(rate("gravity", 3, 1) + wz * gx, wx * gz);
    }
    turning += cmd[3 * i + 2] * v["gyro"][3 * i + 2];
    if (!moving) {
      upright -= v["gravity"][3 * i + 2];
      standing += 1.0;
    }
  }
  std::vector<std::string> bad;
  if (!joints.within(kSlopeLow, kSlopeHigh)) {
    bad.push_back(text("dq is not the speed of q: wrong sign or unit (factor %.2f, expected 1)", joints.value()));
  } else {
    for (std::size_t m = 0; m < kJoints; ++m) {
      if (!joint[m].within(kJointSlopeLow, kJointSlopeHigh)) {
        bad.push_back(
          "dq of joint " + std::to_string(m) + " is not the speed of its q" +
          text(" (factor %.2f, expected 1)", joint[m].value()));
      }
    }
  }
  for (std::size_t k = 0; k < 2; ++k) {
    if (!body[k].within(kSlopeLow, kSlopeHigh)) {
      bad.push_back(
        std::string("gravity does not turn with the gyro about ") + "xy"[k] +
        text(": wrong sign, unit or axis (factor %.2f, expected 1)", body[k].value()));
    }
  }
  if (!(turning > 0.0)) {
    bad.push_back("the gyro shows no turn, or one against the command");
  }
  if (!(standing > 0.0) || upright / standing < kMinUpright) {
    bad.push_back("gravity does not point down while the robot stands");
  }
  return bad;
}

std::vector<std::string> check_recording(const Plan & p, const std::string & path)
{
  std::vector<std::string> bad;
  std::map<std::string, npy::Array> z;
  try {
    z = npy::load_npz(path);
  } catch (const std::exception & e) {
    // The ledger and exclusions.csv carry this text: no local directory in it.
    std::string why = e.what();
    const auto at = why.find(path);
    if (at != std::string::npos) {
      why.replace(at, path.size(), fs::path(path).filename().string());
    }
    return {"not readable: " + why};
  }
  const std::map<std::string, std::size_t> columns = {
    {"gyro", 3}, {"gravity", 3}, {"cmd", 3}, {"q", kJoints}, {"dq", kJoints}, {"action", kJoints}};
  if (z.count("t") == 0 || z.at("t").shape.size() != 1 || z.at("t").shape[0] < 2) {
    return {"no timestamps: needs a 1-D array 't' in seconds"};
  }
  const std::vector<double> t = z.at("t").as_doubles();
  std::map<std::string, std::vector<double>> v;
  for (const auto & [name, cols] : columns) {
    const auto it = z.find(name);
    if (it == z.end() || it->second.shape != std::vector<std::size_t>{t.size(), cols}) {
      bad.push_back("array '" + name + "' is missing or not [ticks, " + std::to_string(cols) + "]");
      continue;
    }
    v[name] = it->second.as_doubles();
    if (!std::all_of(v[name].begin(), v[name].end(), [](double x) {return std::isfinite(x);})) {
      bad.push_back("array '" + name + "' contains NaN or Inf");
    }
  }
  if (!bad.empty()) {
    return bad;
  }

  double gap = 0.0;
  bool forward = true;
  for (std::size_t i = 1; i < t.size(); ++i) {
    forward = forward && t[i] > t[i - 1];  // false for NaN as well
    gap = std::max(gap, t[i] - t[i - 1]);
  }
  if (!forward) {
    return {"timestamps do not increase"};
  }
  const double span = t.back() - t.front() + kTick;
  try {
    const Meta m = meta_of(z);
    bad = check_identity(p, m);
    for (const char * key : {"recording", "boot_id_end", "uptime_end_s", "robot_tick_end_ms", "end_reason"}) {
      if (m.count(key) == 0) {
        bad.push_back(std::string("metadata: '") + key + "' is missing");
      }
    }
    if (!bad.empty()) {
      return bad;
    }
    if (m.at("recording") != fs::path(path).stem().string()) {
      bad.push_back("the log says it is " + m.at("recording"));
    }
    if (m.at("end_reason") != "completed") {
      bad.push_back("the sequence did not complete: " + m.at("end_reason"));
    }
    if (m.at("boot_id") != m.at("boot_id_end")) {
      bad.push_back("the computer restarted during the recording");
    }
    const double up = number(m, "uptime_end_s") - number(m, "uptime_start_s");
    const double tick = (number(m, "robot_tick_end_ms") - number(m, "robot_tick_start_ms")) / 1000.0;
    if (std::abs(up - (span - kTick)) > kMaxClockError || std::abs(tick - (span - kTick)) > kMaxClockError) {
      bad.push_back(text("clocks disagree: uptime %.1f s, robot tick %.1f s", up, tick) +
        text(", log %.1f s", span - kTick));
    }
  } catch (const std::exception & e) {
    return {e.what()};
  }
  if (span < p.seconds - 0.5 || span > p.seconds + 2.0) {
    bad.push_back(text("length %.1f s, planned %.1f s", span, p.seconds));
  }
  const double missing = 1.0 - static_cast<double>(t.size()) * kTick / span;
  if (missing > kMaxMissing) {
    bad.push_back(text("%.1f percent of the ticks missing (longest gap %.3f s)", 100.0 * missing, gap));
  }

  const auto & c = v["cmd"];
  int starts = 0;
  int stops = 0;
  bool walks = false;
  bool turns = false;
  bool stands = false;
  double fastest = 0.0;
  bool was = false;
  for (std::size_t i = 0; i < t.size(); ++i) {
    const double speed = std::hypot(c[3 * i], c[3 * i + 1]);
    const bool moving = speed > 0.0 || c[3 * i + 2] != 0.0;
    fastest = std::max(fastest, speed);
    walks = walks || speed >= 0.2 - 1e-6;
    turns = turns || std::abs(c[3 * i + 2]) > 0.05;
    stands = stands || !moving;
    starts += i > 0 && moving && !was ? 1 : 0;
    stops += i > 0 && !moving && was ? 1 : 0;
    was = moving;
  }
  if (!stands || !walks || !turns || starts < 2 || stops < 2) {
    bad.push_back("commands must mix standing, walking at 0.2 m/s or more, turns, 2 starts and 2 stops");
  }
  if (fastest > 0.5 + 1e-6) {
    bad.push_back(text("commanded %.2f m/s, planned at most 0.5", fastest));
  }
  const auto & g = v["gravity"];
  double tilt = 0.0;
  for (std::size_t i = 0; i < t.size(); ++i) {
    const double norm = std::sqrt(
      g[3 * i] * g[3 * i] + g[3 * i + 1] * g[3 * i + 1] + g[3 * i + 2] * g[3 * i + 2]);
    if (!(norm > 0.5)) {
      bad.push_back("gravity vector is not a direction");
      return bad;
    }
    tilt = std::max(tilt, std::acos(std::max(-1.0, std::min(1.0, -g[3 * i + 2] / norm))));
  }
  tilt *= 180.0 / 3.141592653589793;
  if (tilt > kMaxTiltDeg) {
    bad.push_back(text("tilt reached %.0f degrees: a stopped trial, not a healthy recording", tilt));
  }
  const auto physics = check_physics(t, v);
  bad.insert(bad.end(), physics.begin(), physics.end());
  return bad;
}

std::string check_policy(const phm_bench::PolicyMlp & policy, const std::string & path)
{
  if (!policy.action_head) {
    return "";
  }
  auto z = npy::load_npz(path);
  std::map<std::string, std::vector<double>> v;
  for (const char * name : {"gyro", "gravity", "cmd", "q", "dq", "action"}) {
    v[name] = z.at(name).as_doubles();
  }
  const std::size_t ticks = v["action"].size() / kJoints;
  std::vector<double> latent(policy.latent_dim());
  std::vector<double> obs(9 + 3 * kJoints);
  std::vector<double> action(kJoints);
  std::vector<double> error;
  for (std::size_t t = 1; t < ticks; ++t) {
    for (std::size_t i = 0; i < 3; ++i) {
      obs[i] = v["gyro"][3 * t + i];
      obs[3 + i] = v["gravity"][3 * t + i];
      obs[6 + i] = v["cmd"][3 * t + i];
    }
    for (std::size_t m = 0; m < kJoints; ++m) {
      obs[9 + m] = v["q"][kJoints * t + m] - policy.q0[m];
      obs[21 + m] = v["dq"][kJoints * t + m];
      obs[33 + m] = v["action"][kJoints * (t - 1) + m];
    }
    policy.run(obs.data(), latent.data(), action.data());
    double worst = 0.0;
    for (std::size_t m = 0; m < kJoints; ++m) {
      const double off = std::abs(action[m] - v["action"][kJoints * t + m]);
      worst = std::isfinite(off) ? std::max(worst, off) : 1e30;  // NaN is no agreement
    }
    error.push_back(worst);
  }
  std::nth_element(error.begin(), error.begin() + static_cast<long>(error.size() / 2), error.end());
  const double median = error[error.size() / 2];
  return median <= kMaxActionError ? "" :
         text("the policy file does not reproduce the logged actions (median error %.5f)", median);
}

std::vector<Indexed> index_campaign(const std::string & root)
{
  std::vector<Indexed> all;
  for (const auto & e : fs::recursive_directory_iterator(root)) {
    if (!e.is_regular_file() || e.path().extension() != ".npz" || e.path().parent_path() == root) {
      continue;
    }
    try {
      all.push_back(
        {fs::relative(e.path().parent_path(), root).string(), e.path().filename().string(),
          read_meta(e.path().string()), sample_hashes(e.path().string())});
    } catch (const std::exception &) {
      continue;  // unreadable: its own check says so
    }
  }
  std::sort(
    all.begin(), all.end(), [](const Indexed & a, const Indexed & b) {return a.name < b.name;});
  return all;
}

namespace
{

// Days that were repeated and logs of stopped trials: kept, never scored.
bool set_aside(const std::string & day)
{
  return day.find('/') != std::string::npos;
}

// Stopped trials and refused exports share the boot of their cycle.
bool aside_from_day(const std::string & day)
{
  return day.find("/stopped") != std::string::npos || day.find("/refused") != std::string::npos;
}

const Indexed * find(
  const std::vector<Indexed> & all, const std::string & day, const std::string & name)
{
  for (const auto & x : all) {
    if (x.day == day && x.name == name) {
      return &x;
    }
  }
  return nullptr;
}

}  // namespace

std::string find_copy(
  const std::vector<Indexed> & all, const std::string & day, const std::string & name)
{
  const Indexed * own = find(all, day, name);
  if (own == nullptr) {
    return "";
  }
  const std::set<uint64_t> mine(own->samples.begin(), own->samples.end());
  for (const auto & x : all) {
    if (&x == own || x.day.find("/refused") != std::string::npos) {
      continue;  // never scored: another export of a trial, or a file copied by mistake
    }
    std::size_t shared = 0;
    for (uint64_t h : x.samples) {
      shared += mine.count(h);
    }
    if (shared >= 5) {  // as in the evaluation's leakage check
      return x.name;
    }
  }
  return "";
}

std::vector<std::string> check_power_cycle(
  const Plan & p, const std::vector<Indexed> & all, const std::string & day,
  const std::string & name)
{
  const Indexed * own = find(all, day, name);
  if (own == nullptr) {
    return {"not readable"};
  }
  std::map<std::string, std::size_t> number_of;
  for (std::size_t i = 1; i <= p.recordings(); ++i) {
    number_of[recording_name(p, day, i)] = i;
  }
  std::vector<std::string> bad;
  if (number_of.count(name) == 0) {
    return {"not in the plan"};
  }
  const std::size_t mine = number_of.at(name);
  try {
    for (const auto & x : all) {
      if (&x == own || aside_from_day(x.day)) {
        continue;  // a stopped trial shares the boot of its cycle
      }
      for (const char * key : {"controller", "config_sha256"}) {
        if (!set_aside(x.day) && x.meta.at(key) != own->meta.at(key)) {
          bad.push_back(std::string(key) + " differs from " + x.name);
        }
      }
      const bool same_boot = x.meta.at("boot_id") == own->meta.at("boot_id");
      const bool same_cycle = x.day == day && number_of.count(x.name) > 0 &&
        cycle_of(p, number_of.at(x.name)) == cycle_of(p, mine);
      if (same_cycle && !same_boot) {
        bad.push_back("restarted since " + x.name + ", which is in the same power cycle");
      } else if (!same_cycle && same_boot) {
        bad.push_back("no restart since " + x.name + ", which is in another power cycle");
      } else if (same_cycle) {
        const bool later = number_of.at(x.name) < mine;
        const Meta & first = later ? x.meta : own->meta;
        const Meta & second = later ? own->meta : x.meta;
        if (!(number(first, "uptime_end_s") < number(second, "uptime_start_s")) ||
          !(number(first, "robot_tick_end_ms") < number(second, "robot_tick_start_ms")))
        {
          bad.push_back("out of order with " + x.name);
        }
      }
    }
  } catch (const std::exception &) {
    bad.push_back("a recording lacks metadata");
  }
  return bad;
}

std::vector<std::string> ledger_problems(
  const Plan & p, const std::string & root, const std::string & day);
std::vector<std::string> day_file_problems(
  const std::string & root, const std::string & day, const std::string & reference);
std::vector<std::string> time_problems(
  const std::string & root, const std::string & day, const std::string & next);

std::vector<std::string> preflight(
  const Plan & p, const std::string & root, const std::string & day, std::size_t number,
  const Meta & identity)
{
  auto bad = check_identity(p, identity);
  if (!bad.empty()) {
    return bad;
  }
  const std::string cycle = cycle_of(p, number);
  // Day A comes first, unless it had to be repeated after day B.
  const std::string other = day == "p1A" ? "p1B" : "p1A";
  const bool other_done = fs::exists(day_dir(root, other) + "/seal.csv");
  bad = day_file_problems(root, day, other_done ? other : day == "p1A" ? "" : "p1A");
  if (day != "p1A") {
    try {
      require_sealed(p, root, "p1A");
    } catch (const std::exception & e) {
      bad.push_back(e.what());
    }
  }
  for (const auto & x : index_campaign(root)) {
    if (aside_from_day(x.day)) {
      continue;
    }
    for (const char * key : {"controller", "config_sha256"}) {
      if (!set_aside(x.day) && x.meta.count(key) > 0 && x.meta.at(key) != identity.at(key)) {
        bad.push_back(std::string(key) + " differs from " + x.name);
        return bad;
      }
    }
    const bool same_cycle = x.day == day && x.name.find("_" + cycle + "_") != std::string::npos;
    const bool same_boot = x.meta.count("boot_id") > 0 && x.meta.at("boot_id") == identity.at("boot_id");
    if (same_cycle != same_boot) {
      bad.push_back(
        same_cycle ? "restarted since " + x.name + ", which is in the same power cycle" :
        "no restart since " + x.name + ", which is in another power cycle");
      break;
    }
  }
  return bad;
}

std::vector<std::string> check_new(
  const Plan & p, const std::string & root, const std::string & day, std::size_t number)
{
  const std::string name = recording_name(p, day, number);
  const std::string path = day_dir(root, day) + "/" + name;
  auto bad = check_recording(p, path);
  if (!bad.empty()) {
    return bad;
  }
  const auto all = index_campaign(root);
  bad = check_power_cycle(p, all, day, name);
  const std::string wrong =
    check_policy(phm_bench::load_policy(root + "/policy_mlp.npz"), path);
  const std::string copy = find_copy(all, day, name);
  if (!wrong.empty()) {
    bad.push_back(wrong);
  }
  if (!copy.empty()) {
    bad.push_back("repeats data of " + copy);
  }
  return bad;
}

Meta read_day_file(const std::string & path)
{
  std::ifstream f(path);
  std::string line;
  std::map<std::string, std::string> out;
  if (!f) {
    throw std::runtime_error("cannot read " + path);
  }
  while (std::getline(f, line)) {
    const auto comma = line.find(',');
    if (comma != std::string::npos && comma + 1 < line.size()) {
      out[line.substr(0, comma)] = line.substr(comma + 1);
    }
  }
  return out;
}

std::vector<std::string> check_day(
  const Plan & p, const std::string & root, const std::string & day, const std::string & reference)
{
  std::vector<std::string> bad;
  std::set<std::string> expected;
  const auto all = index_campaign(root);
  const auto policy = phm_bench::load_policy(root + "/policy_mlp.npz");
  for (std::size_t i = 1; i <= p.recordings(); ++i) {
    const std::string name = recording_name(p, day, i);
    expected.insert(name);
    const std::string path = day_dir(root, day) + "/" + name;
    if (!fs::exists(path)) {
      bad.push_back(name + ": missing");
      continue;
    }
    const auto problems = check_recording(p, path);
    for (const auto & b : problems) {
      bad.push_back(name + ": " + b);
    }
    if (!problems.empty()) {
      continue;
    }
    const std::string wrong = check_policy(policy, path);
    if (!wrong.empty()) {
      bad.push_back(name + ": " + wrong);
    }
    for (const auto & b : check_power_cycle(p, all, day, name)) {
      bad.push_back(name + ": " + b);
    }
    const std::string copy = find_copy(all, day, name);
    if (!copy.empty()) {
      bad.push_back(name + ": repeats data of " + copy);
    }
  }
  if (fs::is_directory(day_dir(root, day))) {
    for (const auto & e : fs::directory_iterator(day_dir(root, day))) {
      const std::string name = e.path().filename().string();
      if (e.path().extension() == ".npz" && expected.count(name) == 0) {
        bad.push_back(name + ": not in the plan");
      }
    }
  }
  const auto file = day_file_problems(root, day, reference);
  bad.insert(bad.end(), file.begin(), file.end());
  try {
    const auto more = ledger_problems(p, root, day);
    bad.insert(bad.end(), more.begin(), more.end());
  } catch (const std::exception & e) {
    bad.push_back(e.what());
  }
  return bad;
}

std::vector<std::string> day_file_problems(
  const std::string & root, const std::string & day, const std::string & reference)
{
  std::vector<std::string> bad;
  try {
    const auto d = read_day_file(day_dir(root, day) + "/day.csv");
    for (const auto & k : day_keys()) {
      if (d.count(k) == 0) {
        bad.push_back("day.csv: '" + k + "' is empty");
      }
    }
    if (!bad.empty()) {
      return bad;
    }
    const long number = day_number(d.at("date"));
    if (!reference.empty()) {
      const auto r = read_day_file(day_dir(root, reference) + "/day.csv");
      if (r.count("firmware") == 0 || r.at("firmware") != d.at("firmware")) {
        bad.push_back("day.csv: firmware differs from " + reference);
      }
      if (r.count("date") == 0 || std::abs(number - day_number(r.at("date"))) < 2) {
        bad.push_back("day.csv: must be at least two calendar days from " + reference);
      }
    }
  } catch (const std::exception & e) {
    bad.push_back(std::string("day.csv: ") + e.what());
  }
  return bad;
}

// The times of the accepted recordings of a day: one stretch of recording, on
// the date of day.csv. Judged by the clock of the computer that runs this
// tool. A stretch over midnight is one day. The date is local and the times
// are UTC, so the first recording may lie up to a time zone off.
std::vector<std::string> time_problems(
  const std::string & root, const std::string & day, const std::string & next)
{
  std::vector<long> at;
  std::map<std::size_t, long> started;
  for (const auto & e : read_ledger(root, day)) {
    if (e.event == "preflight") {
      started[e.number] = utc_seconds(e.utc);
    } else if (e.event == "recorded" && started.count(e.number) > 0) {
      at.push_back(started[e.number]);
    }
  }
  if (!next.empty()) {
    at.push_back(utc_seconds(next));
  }
  if (at.empty()) {
    return {};
  }
  std::vector<std::string> bad;
  if (*std::max_element(at.begin(), at.end()) - at.front() > kDaySpan) {
    bad.push_back(
      "more than 12 h since the first recording of the day: a short day is repeated in full, not "
      "topped up");
  }
  if (!std::is_sorted(at.begin(), at.end())) {
    bad.push_back("this computer's clock went back during the day");
  }
  const long date = 86400 * day_number(
    read_day_file(day_dir(root, day) + "/day.csv").at("date"));
  if (at.front() < date - 14 * kHour || at.front() > date + 36 * kHour) {
    bad.push_back("day.csv: the date is not the day of the first recording");
  }
  return bad;
}

// ---------------------------------------------------------------------------
std::string utc_now()
{
  const std::time_t now = std::time(nullptr);
  char out[32];
  std::strftime(out, sizeof(out), "%Y-%m-%dT%H:%M:%SZ", std::gmtime(&now));
  return out;
}

const std::vector<std::string> & stop_reasons()
{
  static const std::vector<std::string> r = {
    "battery_warning", "motor_warning", "lost_operator_link", "person_in_area"};
  return r;
}

const std::vector<std::string> & natural_kinds()
{
  static const std::vector<std::string> k = {
    "slip", "stumble", "fall", "tilt", "sensor_dropout", "controller_fault"};
  return k;
}

namespace
{

constexpr const char * kLedgerHeader = "utc,event,recording,reason,note,kept,previous";

uint64_t text_hash(const std::string & s)
{
  uint64_t h = 1469598103934665603ull;
  for (unsigned char x : s) {
    h = (h ^ x) * 1099511628211ull;
  }
  return h;
}

std::vector<Entry> read_entries(const std::string & path)
{
  std::vector<Entry> out;
  std::ifstream f(path);
  std::string line;
  if (!f) {
    return out;
  }
  if (!std::getline(f, line) || line != kLedgerHeader) {
    throw std::runtime_error(path + ": not a ledger");
  }
  uint64_t before = text_hash(line);
  while (std::getline(f, line)) {
    std::vector<std::string> x;
    std::istringstream s(line);
    for (std::string v; std::getline(s, v, ','); ) {
      x.push_back(v);
    }
    if (x.size() != 7 || x[6] != std::to_string(before)) {
      throw std::runtime_error(path + ": a line was changed or removed");
    }
    before = text_hash(line);
    out.push_back({x[0], x[1], std::stoul(x[2]), x[3], x[4], x[5]});
  }
  return out;
}

void append_entry(const std::string & path, const Entry & e)
{
  read_entries(path);  // refuses to extend a damaged ledger
  std::string last = kLedgerHeader;
  if (fs::exists(path)) {
    std::ifstream f(path);
    for (std::string line; std::getline(f, line); ) {
      last = line;
    }
  } else {
    std::ofstream(path) << kLedgerHeader << '\n';
  }
  const auto clean = [](std::string s) {
      for (char & x : s) {
        x = x == ',' || x == '\n' || x == '\r' ? ';' : x;
      }
      return s;
    };
  std::ofstream f(path, std::ios::app);
  f << e.utc << ',' << e.event << ',' << e.number << ',' << clean(e.reason) << ',' << clean(e.note) <<
    ',' << clean(e.kept) << ',' << text_hash(last) << '\n';
  if (!f) {
    throw std::runtime_error("cannot write " + path);
  }
}

void append(const std::string & root, const std::string & day, const Entry & e)
{
  append_entry(day_dir(root, day) + "/trials.csv", e);
}

// State of a day as its ledger tells it.
struct DayState
{
  std::map<std::size_t, Entry> last;  // latest entry per recording number
  std::size_t stopped = 0;
  bool natural = false;
};

DayState day_state(const std::string & root, const std::string & day)
{
  DayState s;
  for (const auto & e : read_ledger(root, day)) {
    s.stopped += e.event == "stopped" ? 1 : 0;
    s.natural = s.natural || e.event == "natural";
    if (e.event != "natural") {
      s.last[e.number] = e;
    }
  }
  return s;
}

bool scored(const std::string & root)
{
  return fs::exists(root + "/stage1_results") || fs::exists(root + "/stage1_results.partial");
}

// A natural event found after sealing that has not led to a repeat yet.
bool late_event(const std::string & root, const std::string & day)
{
  std::size_t open = 0;
  for (const auto & e : read_entries(root + "/late_events.csv")) {
    open += e.kept == day ? 1 : 0;
  }
  if (open == 0) {
    return false;
  }
  for (const auto & e : read_entries(root + "/repeated/days.csv")) {
    const bool this_day = e.kept.rfind("repeated/" + day + "_", 0) == 0;
    if (this_day && e.reason == "natural_event_after_sealing") {
      const auto n = std::stoul(e.note.substr(0, e.note.find(' ')));  // events it settled
      open -= std::min<std::size_t>(open, n);
    }
  }
  return open > 0;
}

void refuse_if_closed(const std::string & root, const std::string & day)
{
  if (scored(root)) {
    throw std::runtime_error("the stage was scored: no trial can be changed any more");
  }
  if (fs::exists(day_dir(root, day) + "/seal.csv")) {
    throw std::runtime_error(day + " is sealed: no trial can be changed any more");
  }
}

// Why the day cannot go on, or empty.
std::string day_over(const DayState & s)
{
  return s.natural ? "a natural event was recorded: the whole day is repeated" :
         s.stopped >= 2 ? "two stopped trials: the day is stopped" : "";
}

}  // namespace

std::vector<std::string> ledger_problems(
  const Plan & p, const std::string & root, const std::string & day)
{
  std::vector<std::string> bad;
  const DayState s = day_state(root, day);
  if (!day_over(s).empty()) {
    bad.push_back(day_over(s));
  }
  const auto times = time_problems(root, day, "");
  bad.insert(bad.end(), times.begin(), times.end());
  for (std::size_t i = 1; i <= p.recordings(); ++i) {
    const std::string name = recording_name(p, day, i);
    const std::string path = day_dir(root, day) + "/" + name;
    const auto it = s.last.find(i);
    if (it == s.last.end() || it->second.event != "recorded") {
      bad.push_back(name + ": not accepted by check");
    } else if (fs::exists(path) && it->second.kept != std::to_string(content_hash(path))) {
      bad.push_back(name + ": not the file that check accepted");
    }
  }
  return bad;
}

std::vector<Entry> read_ledger(const std::string & root, const std::string & day)
{
  return read_entries(day_dir(root, day) + "/trials.csv");
}

std::vector<std::string> start_trial(
  const Plan & p, const std::string & root, const std::string & day, std::size_t number,
  const Meta & identity, const std::string & now)
{
  refuse_if_closed(root, day);
  const DayState s = day_state(root, day);
  if (!day_over(s).empty()) {
    return {day_over(s)};
  }
  for (std::size_t i = 1; i < number; ++i) {
    const auto it = s.last.find(i);
    if (it == s.last.end() || it->second.event != "recorded") {
      return {recording_name(p, day, i) + " comes first"};
    }
  }
  const auto own = s.last.find(number);
  if (own != s.last.end() && own->second.event == "recorded") {
    return {"already accepted: a completed trial is not repeated"};
  }
  if (own != s.last.end() && own->second.event == "stopped") {
    return {"stopped for " + own->second.reason + ": say first how the cause was resolved"};
  }
  if (own != s.last.end() && own->second.event != "resolved") {
    // A new clearance would let a finished recording be replaced unseen.
    return {"already cleared to record, at " + own->second.utc +
      ": that clearance stays valid; if the trial was stopped, log it first"};
  }
  auto bad = preflight(p, root, day, number, identity);
  if (!bad.empty()) {
    return bad;
  }
  bad = time_problems(root, day, now);
  const long off = utc_seconds(identity.at("utc_start")) - utc_seconds(now);
  if (std::abs(off) > kHour) {
    bad.push_back(
      text("the robot's clock is %.1f h from this computer's: set the wrong one", static_cast<double>(off) / 3600.0));
  }
  const std::string other = day == "p1A" ? "p1B" : "p1A";
  const auto entries = read_ledger(root, other);
  if (!entries.empty() && std::abs(utc_seconds(now) - utc_seconds(entries.back().utc)) < 24 * kHour) {
    bad.push_back("less than 24 h from day " + other);
  }
  if (bad.empty()) {
    append(root, day, {now, "preflight", number, "", "", ""});
  }
  return bad;
}

namespace
{

// Whether two exports come from one run: same boot and same start on both
// clocks. Throws if either has no readable metadata.
bool same_run(const Meta & x, const Meta & y)
{
  return x.at("boot_id") == y.at("boot_id") &&
         std::abs(number(x, "uptime_start_s") - number(y, "uptime_start_s")) < 1.0 &&
         std::abs(number(x, "robot_tick_start_ms") - number(y, "robot_tick_start_ms")) < 1000.0;
}

// Whether a file speaks for the trial of `name`. A damaged file does not, nor
// does one that was put there by mistake: another recording's, or an export of
// a run that is already accepted under its own name.
bool speaks_for(
  const Plan & p, const std::string & root, const std::string & day, const std::string & name,
  const std::string & file)
{
  try {
    const Meta m = read_meta(file);
    if (m.at("recording") != fs::path(name).stem().string()) {
      return false;
    }
    for (const std::string d : {"p1A", "p1B"}) {
      const DayState s = day_state(root, d);
      for (const auto & [other, e] : s.last) {
        const std::string there = recording_name(p, d, other);
        if (e.event == "recorded" && !(d == day && there == name) &&
          same_run(m, read_meta(day_dir(root, d) + "/" + there)))
        {
          return false;
        }
      }
    }
    return true;
  } catch (const std::exception &) {
    return false;
  }
}

// What a file says about the end of its trial: "completed", "stopped" or "".
std::string ending(const std::string & file)
{
  if (fs::path(file).extension() == ".npz") {
    try {
      const Meta m = read_meta(file);
      return m.count("end_reason") == 0 ? "" :
             m.at("end_reason") == "completed" ? "completed" : "stopped";
    } catch (const std::exception &) {
      return "";
    }
  }
  std::ifstream in(file, std::ios::binary);
  const std::string text((std::istreambuf_iterator<char>(in)), {});
  if (!in.good() && text.empty()) {
    throw std::runtime_error("cannot read " + file);
  }
  const std::string key = "\"outcome\": \"";  // the sequence runner's record
  const auto at = text.rfind(key);
  return at == std::string::npos ? "" :
         text.compare(at + key.size(), 9, "complete\"") == 0 ? "completed" : "stopped";
}

}  // namespace

std::vector<std::string> accept_trial(
  const Plan & p, const std::string & root, const std::string & day, std::size_t number,
  const std::string & now)
{
  refuse_if_closed(root, day);
  const DayState s = day_state(root, day);
  const std::string path = day_dir(root, day) + "/" + recording_name(p, day, number);
  const auto own = s.last.find(number);
  if (own != s.last.end() && own->second.event == "recorded") {
    if (fs::exists(path) && own->second.kept == std::to_string(content_hash(path))) {
      return {};
    }
    return {"already accepted: a completed trial is not replaced"};
  }
  if (own == s.last.end() ||
    (own->second.event != "preflight" && own->second.event != "check_failed"))
  {
    return {"no preflight before this recording"};
  }
  if (!fs::exists(path)) {
    return {"no such file"};
  }
  const std::string content = std::to_string(content_hash(path));
  // After a failed check the same run may be exported again, not another one. A
  // refused file that was not of this trial binds nothing.
  const std::string name = recording_name(p, day, number);
  std::string cleared;
  std::string first;
  for (const auto & e : read_ledger(root, day)) {
    if (e.number == number && e.event == "preflight") {
      cleared = e.utc;
      first.clear();
    } else if (e.number == number && e.event == "check_failed" && first.empty() &&
      speaks_for(p, root, day, name, day_dir(root, day) + "/" + e.kept))
    {
      first = e.kept;
    }
  }
  auto bad = check_new(p, root, day, number);
  if (!first.empty() && speaks_for(p, root, day, name, path) &&
    !same_run(read_meta(day_dir(root, day) + "/" + first), read_meta(path)))
  {
    bad.insert(
      bad.begin(), "not the run that " + first + " was exported from: a trial is not replaced");
  }
  if (!bad.empty()) {
    std::size_t n = 1;
    const std::string stem = fs::path(path).stem().string();
    const auto kept = [&]() {return "refused/" + stem + "_" + std::to_string(n) + ".npz";};
    while (fs::exists(day_dir(root, day) + "/" + kept()) &&
      std::to_string(content_hash(day_dir(root, day) + "/" + kept())) != content)
    {
      ++n;
    }
    if (!fs::exists(day_dir(root, day) + "/" + kept())) {
      fs::create_directories(day_dir(root, day) + "/refused");
      fs::copy_file(path, day_dir(root, day) + "/" + kept());
      append(root, day, {now, "check_failed", number, bad.front(), "", kept()});
    }
    return bad;
  }
  std::string note;
  const long off = utc_seconds(read_meta(path).at("utc_start")) - utc_seconds(cleared);
  if (std::abs(off) > kHour) {
    // The day is timed by this computer, so this costs nothing but a warning.
    note = text("the robot's clock was %.1f h off its preflight", static_cast<double>(off) / 3600.0);
  }
  append(root, day, {now, "recorded", number, "", note, content});
  return {};
}

void stop_trial(
  const Plan & p, const std::string & root, const std::string & day, std::size_t number,
  const std::string & reason, const std::string & note, const std::vector<std::string> & files,
  const std::string & now)
{
  refuse_if_closed(root, day);
  const std::string name = recording_name(p, day, number);
  const auto & known = stop_reasons();
  if (std::find(known.begin(), known.end(), reason) == known.end()) {
    std::string list;
    for (const auto & k : known) {
      list += " " + k;
    }
    throw std::runtime_error("'" + reason + "' is not a reason to repeat a trial; reasons:" + list);
  }
  const DayState s = day_state(root, day);
  const auto own = s.last.find(number);
  if (own != s.last.end() && own->second.event == "recorded") {
    throw std::runtime_error(name + " was accepted: a completed trial is not repeated");
  }
  if (own == s.last.end() ||
    (own->second.event != "preflight" && own->second.event != "check_failed"))
  {
    throw std::runtime_error(name + " was not started");
  }
  if (note.empty() || files.empty()) {
    throw std::runtime_error("a stopped trial needs a note and its original files");
  }
  // Every file that belongs to the trial has a say, not only those named.
  const std::string slot = day_dir(root, day) + "/" + name;
  std::vector<std::string> evidence = files;
  std::vector<std::string> refused;  // since the last preflight
  for (const auto & e : read_ledger(root, day)) {
    if (e.number == number && e.event == "preflight") {
      refused.clear();
    } else if (e.number == number && e.event == "check_failed") {
      refused.push_back(day_dir(root, day) + "/" + e.kept);
    }
  }
  if (fs::exists(slot)) {
    refused.push_back(slot);
  }
  for (const auto & f : refused) {  // a file copied there by mistake has none
    if (speaks_for(p, root, day, name, f)) {
      evidence.push_back(f);
    }
  }
  bool stopped = false;
  for (const auto & f : evidence) {
    const std::string end = ending(f);
    if (end == "completed") {
      throw std::runtime_error(f + " says that the trial ran to its end: it is not repeated");
    }
    stopped = stopped || end == "stopped";
  }
  if (!stopped) {
    throw std::runtime_error(
            "none of the files shows that the trial was stopped: give the sequence record (.jsonl) or an "
            "export with its end_reason");
  }
  const std::string kept = "stopped/" + fs::path(name).stem().string() + "_" + std::to_string(s.stopped + 1);
  const std::string target = day_dir(root, day) + "/" + kept;
  fs::create_directories(target);
  for (const auto & f : files) {
    fs::copy_file(f, target + "/" + fs::path(f).filename().string());
  }
  if (fs::exists(slot)) {  // exported in place: keep it, free the name
    fs::rename(slot, target + "/exported_" + name);
  }
  append(root, day, {now, "stopped", number, reason, note, kept});
}

void resolve_stop(
  const Plan & p, const std::string & root, const std::string & day, std::size_t number,
  const std::string & note, const std::string & now)
{
  refuse_if_closed(root, day);
  const DayState s = day_state(root, day);
  const auto own = s.last.find(number);
  if (!day_over(s).empty()) {
    throw std::runtime_error(day_over(s));
  }
  if (own == s.last.end() || own->second.event != "stopped" || note.empty()) {
    throw std::runtime_error(
            recording_name(p, day, number) + ": only a stopped trial is resolved, with a note");
  }
  append(root, day, {now, "resolved", number, own->second.reason, note, ""});
}

void natural_event(
  const Plan & p, const std::string & root, const std::string & day, std::size_t number,
  const std::string & kind, const std::string & note, const std::string & now)
{
  if (scored(root)) {
    throw std::runtime_error(
            "the stage was scored: no recording can be left out any more; report the event with the result");
  }
  recording_name(p, day, number);  // in the plan
  const auto & known = natural_kinds();
  if (std::find(known.begin(), known.end(), kind) == known.end() || note.empty()) {
    std::string list;
    for (const auto & k : known) {
      list += " " + k;
    }
    throw std::runtime_error("a natural event needs a note and a kind of:" + list);
  }
  if (fs::exists(day_dir(root, day) + "/seal.csv")) {  // the seal covers the day's own ledger
    append_entry(root + "/late_events.csv", {now, "natural", number, kind, note, day});
    return;
  }
  append(root, day, {now, "natural", number, kind, note, ""});
}

std::string repeat_day(
  const Plan & p, const std::string & root, const std::string & day, const std::string & note,
  const std::string & now)
{
  const bool late = !scored(root) && late_event(root, day);
  if (!late) {
    refuse_if_closed(root, day);
  }
  const DayState s = day_state(root, day);
  std::size_t accepted = 0;
  for (const auto & [number, e] : s.last) {
    accepted += e.event == "recorded" ? 1 : 0;
  }
  std::size_t events = 0;
  for (const auto & e : read_entries(root + "/late_events.csv")) {
    events += e.kept == day ? 1 : 0;
  }
  for (const auto & e : read_entries(root + "/repeated/days.csv")) {
    if (e.kept.rfind("repeated/" + day + "_", 0) == 0 && e.reason == "natural_event_after_sealing") {
      events -= std::min<std::size_t>(events, std::stoul(e.note.substr(0, e.note.find(' '))));
    }
  }
  const std::string reason = late ? "natural_event_after_sealing" : s.natural ? "natural_event" : s.stopped >= 2 ? "two_stopped_trials" :
    accepted < p.recordings() ? "incomplete_day" : "";
  if (reason.empty()) {
    throw std::runtime_error(day + " is complete: it is not repeated");
  }
  if (note.empty()) {
    throw std::runtime_error("repeating a day needs a note");
  }
  std::size_t n = 1;
  while (fs::exists(root + "/repeated/" + day + "_" + std::to_string(n))) {
    ++n;
  }
  const std::string kept = "repeated/" + day + "_" + std::to_string(n);
  fs::create_directories(root + "/repeated");
  append_entry(root + "/repeated/days.csv", {now, "day_repeated", accepted, reason,
      late ? std::to_string(events) + " event(s): " + note : note, kept});
  fs::rename(day_dir(root, day), root + "/" + kept);
  fs::create_directories(day_dir(root, day));
  return reason + ", kept in " + kept;
}

std::string exclusion_order(
  const std::string & root, const std::vector<std::string> & days, const std::string & scored_utc)
{
  std::string s = "utc,where,event,recording,reason,note,kept\n";
  const auto line = [&s](const std::string & where, const Entry & e) {
      s += e.utc + "," + where + "," + e.event + "," + std::to_string(e.number) + "," + e.reason + "," +
        e.note + "," + e.kept + "\n";
    };
  std::map<std::string, std::string> sealed;
  for (const auto & day : days) {
    const Meta m = read_day_file(day_dir(root, day) + "/seal.csv");
    sealed[day] = m.at("sealed_utc");
    for (const auto & e : read_ledger(root, day)) {
      if (e.utc > sealed[day]) {
        throw std::runtime_error(day + ": a trial was changed after the day was sealed");
      }
      if (e.event != "recorded" || !e.note.empty()) {
        line(day, e);
      }
    }
    if (sealed[day] > scored_utc) {
      throw std::runtime_error(day + " was sealed after scoring began");
    }
  }
  for (const auto & e : read_entries(root + "/repeated/days.csv")) {
    if (e.utc > scored_utc) {
      throw std::runtime_error("a day was set aside after scoring began");
    }
    line("campaign", e);
    for (const auto & x : read_entries(root + "/" + e.kept + "/trials.csv")) {
      line(e.kept, x);  // of a day that was set aside, everything
    }
  }
  for (const auto & e : read_entries(root + "/late_events.csv")) {
    if (e.utc > scored_utc) {
      throw std::runtime_error("a natural event was logged after scoring began");
    }
    line("after sealing", e);
  }
  for (const auto & [day, utc] : sealed) {
    s += utc + "," + day + ",sealed,,,,\n";
  }
  return s + scored_utc + ",campaign,scoring_started,,,,\n";
}

void seal_day(
  const Plan & p, const std::string & root, const std::string & day, const std::string & reference)
{
  const auto bad = check_day(p, root, day, reference);
  if (!bad.empty()) {
    throw std::runtime_error("not sealed: " + bad.front());
  }
  const std::string path = day_dir(root, day) + "/seal.csv";
  if (fs::exists(path)) {
    throw std::runtime_error(day + " is already sealed");
  }
  std::ofstream f(path);
  f << "file,content\n";
  for (std::size_t i = 1; i <= p.recordings(); ++i) {
    const std::string name = recording_name(p, day, i);
    f << name << ',' << content_hash(day_dir(root, day) + "/" + name) << '\n';
  }
  for (const char * own : {"day.csv", "trials.csv"}) {
    f << own << ',' << content_hash(day_dir(root, day) + "/" + own) << '\n';
  }
  f << "sealed_utc," << utc_now() << '\n';
  for (const char * shared : {"plan.csv", "policy_mlp.npz"}) {
    f << shared << "," << content_hash(root + "/" + shared) << "\n";
  }
  if (!f) {
    throw std::runtime_error("cannot write " + path);
  }
}

void require_sealed(const Plan & p, const std::string & root, const std::string & day)
{
  if (late_event(root, day)) {
    throw std::runtime_error(day + ": a natural event was logged after sealing: the whole day is repeated");
  }
  std::ifstream f(day_dir(root, day) + "/seal.csv");
  std::string line;
  if (!std::getline(f, line)) {
    throw std::runtime_error(day + " is not sealed: the stage is not finished, nothing is scored");
  }
  std::set<std::string> names;
  while (std::getline(f, line)) {
    const auto comma = line.find(',');
    const std::string name = line.substr(0, comma);
    if (name == "sealed_utc") {
      continue;
    }
    const bool shared = name == "plan.csv" || name == "policy_mlp.npz";
    const std::string path = (shared ? root : day_dir(root, day)) + "/" + name;
    if (std::to_string(content_hash(path)) != line.substr(comma + 1)) {
      throw std::runtime_error(day + "/" + name + " changed after the day was sealed");
    }
    names.insert(name);
  }
  for (std::size_t i = 1; i <= p.recordings(); ++i) {
    if (names.count(recording_name(p, day, i)) == 0) {
      throw std::runtime_error(day + "/seal.csv does not list " + recording_name(p, day, i));
    }
  }
}

// ---------------------------------------------------------------------------
Transfer read_transfer(const phm_bench::EvalOutput & o)
{
  const std::string candidate = "fusion_all_or_existing";
  const std::string comparator = "fusion_baselines_or_existing";
  Transfer t;
  int found = 0;
  std::istringstream healthy(o.healthy_csv);
  std::string line;
  std::getline(healthy, line);
  if (line.rfind("detector,threshold,recording_alpha,recordings,healthy_hours,recordings_alarmed,events,", 0) != 0) {
    throw std::runtime_error("healthy.csv: unexpected layout");
  }
  while (std::getline(healthy, line)) {
    std::vector<std::string> f;
    std::istringstream s(line);
    for (std::string x; std::getline(s, x, ','); ) {
      f.push_back(x);
    }
    if (f.at(0) == "existing_combined") {
      t.existing_events = std::stoi(f.at(6));
    } else if (f.at(0) == candidate) {
      t.candidate_events = std::stoi(f.at(6));
      t.hours = std::stod(f.at(4));
      ++found;
    } else if (f.at(0) == comparator) {
      t.comparator_events = std::stoi(f.at(6));
      ++found;
    }
  }
  std::istringstream faults(o.faults_csv);
  std::getline(faults, line);
  if (line.rfind("fault,severity,unit,detector,episodes,active,detected,", 0) != 0) {
    throw std::runtime_error("faults.csv: unexpected layout");
  }
  std::set<std::string> exact;
  for (const auto & s : phm_bench::fault_specs()) {
    if (s.exact_hold) {
      exact.insert(s.name);
    }
  }
  double sum[2] = {0.0, 0.0};
  int cells[2] = {0, 0};
  while (std::getline(faults, line)) {
    const auto open = line.find('"');
    const auto close = line.find('"', open + 1);
    const std::string fault = line.substr(0, line.find(','));
    std::vector<std::string> f;  // detector, episodes, active, detected, ...
    std::istringstream s(line.substr(close + 2));
    for (std::string x; std::getline(s, x, ','); ) {
      f.push_back(x);
    }
    const int which = f.at(0) == candidate ? 0 : f.at(0) == comparator ? 1 : -1;
    if (which < 0 || exact.count(fault) > 0 || std::stoi(f.at(2)) == 0) {
      continue;
    }
    sum[which] += std::stod(f.at(3)) / std::stod(f.at(2));
    ++cells[which];
  }
  if (found != 2 || cells[0] == 0 || cells[0] != cells[1]) {
    throw std::runtime_error("transfer results are incomplete");
  }
  t.candidate_detection = sum[0] / cells[0];
  t.comparator_detection = sum[1] / cells[1];
  return t;
}

Verdict stage1_rule(const Transfer & a, const Transfer & b)
{
  Verdict v;
  v.events = a.candidate_events + b.candidate_events;
  v.events_per_hour = v.events / (a.hours + b.hours);
  v.candidate_detection = 0.5 * (a.candidate_detection + b.candidate_detection);
  v.comparator_detection = 0.5 * (a.comparator_detection + b.comparator_detection);
  v.too_many_alarms = v.events >= 16;
  v.detection_not_higher = !(v.candidate_detection > v.comparator_detection);
  v.stop = v.too_many_alarms || v.detection_not_higher;
  return v;
}

phm_bench::EvalOutput run_transfer(
  const Plan & p, const std::string & root, const std::string & from, const std::string & to,
  int threads)
{
  const std::string manifest = from + "_to_" + to + ".csv";
  {
    std::ofstream f(root + "/" + manifest);
    f << "file,session,split\n";
    for (const auto & day : {from, to}) {
      for (std::size_t i = 1; i <= p.recordings(); ++i) {
        const std::string cycle = cycle_of(p, i);
        f << day << '/' << recording_name(p, day, i) << ',' << day << '_' << cycle << ',' <<
          (day == to ? "eval" : sets_threshold(cycle) ? "threshold" : "fit") << '\n';
      }
    }
    if (!f) {
      throw std::runtime_error("cannot write " + root + "/" + manifest);
    }
  }
  phm_bench::EvalConfig cfg;
  cfg.horizon = 100;
  cfg.alpha = p.alpha();
  cfg.ood_threshold = p.latent_limit;
  cfg.threads = threads;
  cfg.bootstrap = 200;  // intervals are not part of the rule
  return phm_bench::evaluate_recordings(phm_bench::load_dataset(root, manifest), cfg);
}

// ---------------------------------------------------------------------------
RestartVariability restart_variability(
  const std::vector<std::vector<std::vector<double>>> & scores)
{
  double between = 0.0;
  double within = 0.0;
  RestartVariability r;
  const std::size_t m = scores.at(0).at(0).size();
  for (const auto & day : scores) {
    double grand = 0.0;
    std::vector<double> means;
    for (const auto & cycle : day) {
      if (cycle.size() != m || m < 2 || day.size() < 2) {
        throw std::invalid_argument("restart variability: needs equal cycles of 2 or more");
      }
      double mean = 0.0;
      for (double v : cycle) {
        mean += v / static_cast<double>(m);
      }
      for (double v : cycle) {
        within += (v - mean) * (v - mean);
      }
      means.push_back(mean);
      grand += mean / static_cast<double>(day.size());
    }
    for (double v : means) {
      between += static_cast<double>(m) * (v - grand) * (v - grand);
    }
    r.df_restarts += day.size() - 1;
    r.df_recordings += day.size() * (m - 1);
  }
  const double size = static_cast<double>(m);
  const double ms_between = between / static_cast<double>(r.df_restarts);
  const double ms_within = within / static_cast<double>(r.df_recordings);
  r.between_recordings = std::sqrt(ms_within);
  r.between_restarts = std::sqrt(std::max(0.0, (ms_between - ms_within) / size));
  phm_core::numpy_random::Generator g(20261221);
  const auto chi_square = [&g](std::size_t df) {
      double s = 0.0;
      for (std::size_t i = 0; i < df; ++i) {
        const double z = g.standard_normal();
        s += z * z;
      }
      return s;
    };
  std::vector<double> draws;
  for (int i = 0; i < 100000; ++i) {
    const double b = between / chi_square(r.df_restarts);
    const double w = within / chi_square(r.df_recordings);
    draws.push_back(std::sqrt(std::max(0.0, (b - w) / size)));
  }
  r.lo = phm_core::quantile(draws, 0.025);
  r.hi = phm_core::quantile(draws, 0.975);
  return r;
}

std::string restart_summary(
  const Plan & p, const std::string & root, const std::vector<std::string> & days)
{
  const auto policy = phm_bench::load_policy(root + "/policy_mlp.npz");
  const auto & names = phm_bench::DetectorBank::names();
  const std::array<std::string, 2> detector = {"fusion_all", "fusion_baselines"};
  std::array<std::vector<std::vector<std::vector<double>>>, 2> scores;
  std::array<int, 2> alarmed{};
  std::array<int, 2> events{};
  int tested = 0;
  for (const auto & day : days) {
    // Every recording as "eval" here only means: not used by the loader.
    const std::string manifest = day + "_restarts.csv";
    {
      std::ofstream f(root + "/" + manifest);
      f << "file,session,split\n";
      for (std::size_t i = 1; i <= p.recordings(); ++i) {
        const std::string cycle = cycle_of(p, i);
        f << day << '/' << recording_name(p, day, i) << ',' << day << '_' << cycle << ',' <<
          (sets_threshold(cycle) ? "threshold" : "fit") << '\n';
      }
    }
    const auto data = phm_bench::load_dataset(root, manifest);
    fs::remove(root + "/" + manifest);
    std::vector<phm_core::StreamRecording> fit;
    std::vector<phm_core::StreamRecording> threshold;
    for (const auto & r : data.recordings) {
      (r.split == phm_bench::Split::kFit ? fit : threshold).push_back(phm_bench::to_stream(r, policy));
    }
    phm_bench::EvalConfig cfg;
    cfg.alpha = p.alpha();
    cfg.ood_threshold = p.latent_limit;
    phm_bench::DetectorBank bank(fit, threshold, cfg);
    std::array<std::vector<std::vector<double>>, 2> trace;
    for (auto s : threshold) {
      // The detectors were not fitted on it; only the threshold was, and it is not used here.
      s.group += " (score only)";
      const auto run = bank.run(s);
      for (std::size_t d = 0; d < 2; ++d) {
        trace[d].push_back(
          run[static_cast<std::size_t>(
              std::find(names.begin(), names.end(), detector[d]) - names.begin())].score);
      }
    }
    tested += static_cast<int>(threshold.size());
    for (std::size_t d = 0; d < 2; ++d) {
      std::vector<double> top;
      for (const auto & t : trace[d]) {
        top.push_back(*std::max_element(t.begin() + static_cast<std::ptrdiff_t>(cfg.warmup), t.end()));
      }
      scores[d].emplace_back();
      for (std::size_t c = 0; c < kThresholdCycles; ++c) {
        std::vector<double> logs;
        double limit = 0.0;
        for (std::size_t i = 0; i < top.size(); ++i) {
          if (i / p.per_cycle == c) {
            logs.push_back(std::log2(std::max(top[i], 1e-6)));
          } else {
            limit = std::max(limit, top[i]);
          }
        }
        scores[d].back().push_back(logs);
        for (std::size_t i = c * p.per_cycle; i < (c + 1) * p.per_cycle; ++i) {
          std::vector<uint8_t> alarm;
          for (double v : trace[d][i]) {
            alarm.push_back(v > limit ? 1 : 0);
          }
          const auto n = static_cast<int>(phm_bench::alarm_events(alarm, cfg.warmup).size());
          events[d] += n;
          alarmed[d] += n > 0 ? 1 : 0;
        }
      }
    }
  }
  using phm_core::fmt::fixed;
  std::string s = "detector,sd_between_recordings_log2,sd_between_restarts_log2,lo,hi,df_restarts,"
    "df_recordings,leave_one_cycle_out_recordings,alarmed,events,expected_alarmed_without_restart_effect\n";
  for (std::size_t d = 0; d < 2; ++d) {
    const auto r = restart_variability(scores[d]);
    s += detector[d] + "," + fixed(r.between_recordings, 3) + "," + fixed(r.between_restarts, 3) + "," +
      fixed(r.lo, 3) + "," + fixed(r.hi, 3) + "," + std::to_string(r.df_restarts) + "," +
      std::to_string(r.df_recordings) + "," + std::to_string(tested) + "," +
      std::to_string(alarmed[d]) + "," + std::to_string(events[d]) + "," +
      fixed(tested / (2.0 * static_cast<double>(p.per_cycle) + 1.0), 1) + "\n";
  }
  return s;
}

// ---------------------------------------------------------------------------
namespace
{

npy::Array meta_array(const Meta & m)
{
  std::string s;
  for (const auto & [key, value] : m) {
    s += key + "=" + value + "\n";
  }
  npy::Array a;
  a.descr = "|u1";
  a.shape = {s.size()};
  a.bytes.assign(s.begin(), s.end());
  return a;
}

// 14:00 on the day, five minutes per recording and ten per power cycle.
std::string rehearsal_time(const Plan & p, const std::string & day, std::size_t i)
{
  const std::size_t minutes = 5 * (i - 1) + 10 * ((i - 1) / p.per_cycle);
  char out[80];
  std::snprintf(
    out, sizeof(out), "2000-01-%sT%02zu:%02zu:00Z", day == "p1A" ? "03" : "05", 14 + minutes / 60,
    minutes % 60);
  return out;
}

// Rewrites a rehearsal recording after `change` edited its arrays.
void rewrite(
  const std::string & path,
  const std::function<void(std::map<std::string, npy::Array> &, Meta &)> & change)
{
  auto z = npy::load_npz(path);
  Meta m = meta_of(z);
  change(z, m);
  z["meta"] = meta_array(m);
  npy::save_npz(path, std::vector<std::pair<std::string, npy::Array>>(z.begin(), z.end()));
}

}  // namespace

void write_rehearsal(Plan p, const std::string & root)
{
  p.sequence = std::string(64, 'a');
  p.rehearsal = true;
  fs::create_directories(root);
  phm_bench::save_policy(root + "/policy_mlp.npz", phm_bench::synthetic_policy());
  write_plan(root, p);
  p = read_plan(root);
  const auto ticks = static_cast<std::size_t>(std::llround(p.seconds / kTick));
  uint64_t seed = 910000;
  for (const std::string day : {"p1A", "p1B"}) {
    fs::create_directories(day_dir(root, day));
    for (std::size_t i = 1; i <= p.recordings(); ++i) {
      // The simulator draws its own commands; take the next session that mixes
      // what the plan asks for.
      const std::string path = day_dir(root, day) + "/" + recording_name(p, day, i);
      for (int attempt = 0; ; ++attempt) {
        const auto r = phm_bench::simulate_session(seed++, ticks).recording;
        const auto part = [&](std::size_t first, std::size_t count) {
            std::vector<float> v;
            for (std::size_t t = 0; t < ticks; ++t) {
              v.insert(v.end(), r.x.row(t) + first, r.x.row(t) + first + count);
            }
            return npy::Array::from_floats(v, {ticks, count});
          };
        const auto whole = [&](const Matrix & m, double limit) {
            std::vector<float> v;
            for (double x : m.data) {
              v.push_back(static_cast<float>(std::max(-limit, std::min(limit, x))));
            }
            return npy::Array::from_floats(v, {m.rows, m.cols});
          };
        // Power on about 10 minutes before the first recording of a cycle, one
        // recording every 5 minutes; the robot's counter starts 20 s earlier.
        const double up = 600.0 + 300.0 * static_cast<double>((i - 1) % p.per_cycle);
        const double length = static_cast<double>(ticks - 1) * kTick;
        const std::string boot = "rehearsal-boot-" + day + "-" + cycle_of(p, i);
        const auto whole_number = [](double v) {return std::to_string(std::llround(v));};
        const Meta meta = {
          {"format", kFormat}, {"recording", fs::path(path).stem().string()}, {"boot_id", boot},
          {"boot_id_end", boot}, {"uptime_start_s", text("%.2f", up)},
          {"uptime_end_s", text("%.2f", up + length)},
          {"robot_tick_start_ms", whole_number(1000.0 * (up + 20.0))},
          {"robot_tick_end_ms", whole_number(1000.0 * (up + 20.0 + length))},
          {"utc_start", rehearsal_time(p, day, i)}, {"policy_onnx_sha256", p.onnx},
          {"policy_data_sha256", p.onnx_data}, {"controller", "rehearsal"},
          {"config_sha256", std::string(64, 'c')}, {"sequence_sha256", p.sequence},
          {"ticks_planned", std::to_string(ticks)}, {"end_reason", "completed"}};
        std::vector<double> t(ticks);
        for (std::size_t k = 0; k < ticks; ++k) {
          t[k] = 1000.0 * static_cast<double>(i) + static_cast<double>(k) * kTick;
        }
        npy::save_npz(
          path, {
            {"gyro", part(0, 3)}, {"q", part(phm_bench::kQ, kJoints)},
            {"dq", part(phm_bench::kDq, kJoints)}, {"gravity", whole(r.gravity, 1.0)},
            {"cmd", whole(r.cmd, 10.0)}, {"action", whole(r.action, 100.0)},
            {"t", npy::Array::from_doubles(t, {ticks})}, {"meta", meta_array(meta)}});
        if (check_recording(p, path).empty()) {
          break;
        }
        if (attempt > 2000) {
          throw std::runtime_error("rehearsal: no synthetic session fits a plan this short");
        }
      }
    }
    std::ofstream f(day_dir(root, day) + "/day.csv");
    f << "date," << (day == "p1A" ? "2000-01-03" : "2000-01-05") <<
      "\nfirmware,synthetic\n";
    f.close();
    for (std::size_t i = 1; i <= p.recordings(); ++i) {
      append(root, day, {rehearsal_time(p, day, i), "preflight", i, "", "rehearsal", ""});
      append(
        root, day, {rehearsal_time(p, day, i), "recorded", i, "", "",
          std::to_string(content_hash(day_dir(root, day) + "/" + recording_name(p, day, i)))});
    }
  }
}

void break_rehearsal(const Plan & p, const std::string & root, const std::string & kind)
{
  if (!p.rehearsal) {
    throw std::runtime_error("only a rehearsal can be broken on purpose");
  }
  const auto file = [&](const std::string & day, std::size_t i) {
      return day_dir(root, day) + "/" + recording_name(p, day, i);
    };
  const std::size_t first_of_c4 = 3 * p.per_cycle + 1;
  if (kind == "missing") {
    fs::remove(file("p1B", 2));
  } else if (kind == "policy") {
    rewrite(
      file("p1B", 1), [](auto &, Meta & m) {m["policy_onnx_sha256"] = std::string(64, 'f');});
  } else if (kind == "restart") {  // never switched off: the boot of the cycle before
    const Meta before = read_meta(file("p1B", first_of_c4 - 1));
    rewrite(
      file("p1B", first_of_c4), [&](auto &, Meta & m) {
        m["boot_id"] = m["boot_id_end"] = before.at("boot_id");
      });
  } else if (kind == "warm-reboot") {  // the computer was rebooted, the robot was not
    rewrite(
      file("p1B", first_of_c4), [](auto &, Meta & m) {
        for (const char * key : {"robot_tick_start_ms", "robot_tick_end_ms"}) {
          m[key] = std::to_string(std::stoll(m[key]) + 1800000);
        }
      });
  } else if (kind == "truncated") {
    rewrite(
      file("p1B", 3), [](auto & z, Meta &) {
        for (auto & [name, a] : z) {
          if (name != "meta") {
            const std::size_t rows = a.shape[0];
            a.bytes.resize(a.bytes.size() / rows * (rows * 7 / 10));
            a.shape[0] = rows * 7 / 10;
          }
        }
      });
  } else if (kind == "duplicate") {  // day A's samples under day B's metadata
    auto z = npy::load_npz(file("p1A", 5));
    rewrite(
      file("p1B", 5), [&](auto & own, Meta &) {
        for (const auto & [name, a] : z) {
          if (name != "meta" && name != "t") {
            own[name] = a;
          }
        }
      });
  } else if (kind == "sign") {  // joint speeds with the wrong sign
    rewrite(
      file("p1B", 4), [](auto & z, Meta &) {
        auto v = z.at("dq").as_doubles();
        for (double & x : v) {
          x = -x;
        }
        z["dq"] = npy::Array::from_doubles(v, z.at("dq").shape);
      });
  } else if (kind == "swap") {  // two thighs in each other's column, only the policy can tell
    rewrite(
      file("p1B", 4), [](auto & z, Meta &) {
        for (const char * name : {"q", "dq"}) {
          auto v = z.at(name).as_doubles();
          for (std::size_t t = 0; t < v.size(); t += kJoints) {
            std::swap(v[t + 4], v[t + 5]);
          }
          z[name] = npy::Array::from_doubles(v, z.at(name).shape);
        }
      });
  } else if (kind == "format") {
    rewrite(file("p1B", 1), [](auto &, Meta & m) {m["format"] = "phm-recording/2";});
  } else if (kind == "schedule") {  // a threshold recording made in a fitting cycle
    const Meta other = read_meta(file("p1B", 1));
    rewrite(
      file("p1B", p.recordings()), [&](auto &, Meta & m) {
        m["boot_id"] = m["boot_id_end"] = other.at("boot_id");
      });
  } else {
    throw std::runtime_error("unknown way to break a rehearsal: " + kind);
  }
}

}  // namespace phm_stage1
