// Copyright 2026 Yusuf Guenena. MIT License.
#include "stage1.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "phm_core/format.hpp"
#include "phm_core/npy.hpp"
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

const std::vector<std::string> & day_keys()
{
  static const std::vector<std::string> k = {
    "date", "policy", "controller", "firmware", "stopped_trials", "events_noted"};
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

}  // namespace

// ---------------------------------------------------------------------------
void write_plan(const std::string & root, const Plan & p)
{
  const std::string path = root + "/plan.csv";
  if (fs::exists(path)) {
    throw std::runtime_error("plan.csv exists; the plan is fixed before the first recording");
  }
  std::ofstream f(path);
  f << "seconds,fit_cycle_1,fit_cycle_2,limit_cycle,latent_limit\n" << p.seconds << ',' << p.cycles[0] << ',' <<
    p.cycles[1] << ',' << p.cycles[2] << ',' << phm_core::fmt::repr(p.latent_limit) << '\n';
  if (!f) {
    throw std::runtime_error("cannot write " + path);
  }
}

Plan read_plan(const std::string & root)
{
  std::ifstream f(root + "/plan.csv");
  std::string header;
  Plan p;
  char c = 0;
  if (!std::getline(f, header) ||
    !(f >> p.seconds >> c >> p.cycles[0] >> c >> p.cycles[1] >> c >> p.cycles[2] >> c >>
    p.latent_limit) ||
    !(p.seconds > 0.0) || p.cycles[0] < 1 || p.cycles[1] < 1 || p.cycles[2] < 1 ||
    !(p.latent_limit >= 0.0))
  {
    throw std::runtime_error(root + "/plan.csv: missing or not a plan");
  }
  return p;
}

std::string cycle_of(const Plan & p, std::size_t number)
{
  if (number < 1 || number > p.recordings()) {
    throw std::invalid_argument("recording number " + std::to_string(number) + " is not in the plan");
  }
  return number <= p.cycles[0] ? "c1" : number <= p.cycles[0] + p.cycles[1] ? "c2" : "c3";
}

std::string recording_name(const Plan & p, const std::string & day, std::size_t number)
{
  char n[24];
  std::snprintf(n, sizeof(n), "%02zu", number);
  return day + "_" + cycle_of(p, number) + "_r" + n + ".npz";
}

// ---------------------------------------------------------------------------
const std::vector<Segment> & command_profile()
{
  static const std::vector<Segment> s = {
    {5.0, 0.0, 0.0}, {6.0, 0.3, 0.0}, {3.0, 0.0, 0.0}, {6.8, 0.0, 0.5}, {3.0, 0.0, 0.0},
    {8.7, 0.2, 0.0}, {3.0, 0.0, 0.0}, {6.8, 0.0, 0.5}, {3.0, 0.0, 0.0}, {3.9, 0.5, 0.0},
    {3.0, 0.0, 0.0}, {3.5, 0.2, 0.5}, {4.3, 0.0, 0.0}};
  return s;
}

Matrix profile_commands(double seconds)
{
  const auto ticks = static_cast<std::size_t>(std::llround(seconds / kTick));
  double total = 0.0;
  for (const auto & s : command_profile()) {
    total += s.seconds;
  }
  const double stretch = seconds / total;  // another length keeps every segment
  Matrix out(ticks, 3);
  for (std::size_t t = 0; t < ticks; ++t) {
    double at = static_cast<double>(t) * kTick;
    for (const auto & s : command_profile()) {
      const double length = s.seconds * stretch;
      if (at < length) {
        const double ramp = std::max(0.0, std::min({1.0, at / 0.5, (length - at) / 0.5}));
        out(t, 0) = s.vx * ramp;
        out(t, 2) = s.wz * ramp;
        break;
      }
      at -= length;
    }
  }
  return out;
}

Footprint profile_footprint(const Matrix & c)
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
std::vector<std::string> check_recording(const Plan & p, const std::string & path)
{
  std::vector<std::string> bad;
  std::map<std::string, npy::Array> z;
  try {
    z = npy::load_npz(path);
  } catch (const std::exception & e) {
    return {std::string("not readable: ") + e.what()};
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
  return bad;
}

std::map<std::string, std::string> read_day_file(const std::string & path)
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
  std::map<uint64_t, std::string> seen;
  for (std::size_t i = 1; i <= p.recordings(); ++i) {
    const std::string name = recording_name(p, day, i);
    expected.insert(name);
    const std::string path = day_dir(root, day) + "/" + name;
    if (!fs::exists(path)) {
      bad.push_back(name + ": missing");
      continue;
    }
    for (const auto & b : check_recording(p, path)) {
      bad.push_back(name + ": " + b);
    }
    const auto [it, fresh] = seen.emplace(content_hash(path), name);
    if (!fresh) {
      bad.push_back(name + ": same content as " + it->second);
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
  try {
    const auto d = read_day_file(day_dir(root, day) + "/day.csv");
    for (const auto & k : day_keys()) {
      if (d.count(k) == 0) {
        bad.push_back("day.csv: '" + k + "' is empty");
      }
    }
    if (d.count("stopped_trials") > 0 && d.at("stopped_trials") != "0" &&
      d.at("stopped_trials") != "1")
    {
      bad.push_back("day.csv: two stopped trials end the day; repeat it in full");
    }
    if (d.count("events_noted") > 0 && d.at("events_noted") != "none") {
      bad.push_back(
        "day.csv: a noted event takes a recording out of the healthy set; the protocol then wants "
        "the day repeated in full");
    }
    if (d.count("date") > 0) {
      const long number = day_number(d.at("date"));
      if (!reference.empty()) {
        const auto r = read_day_file(day_dir(root, reference) + "/day.csv");
        for (const std::string k : {"policy", "controller", "firmware"}) {
          if (d.count(k) > 0 && (r.count(k) == 0 || r.at(k) != d.at(k))) {
            bad.push_back("day.csv: " + k + " differs from " + reference);
          }
        }
        if (r.count("date") == 0 || number - day_number(r.at("date")) < 2) {
          bad.push_back("day.csv: must be at least two calendar days after " + reference);
        }
      }
    }
  } catch (const std::exception & e) {
    bad.push_back(std::string("day.csv: ") + e.what());
  }
  return bad;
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
  f << "day.csv," << content_hash(day_dir(root, day) + "/day.csv") << '\n';
  for (const char * shared : {"plan.csv", "policy_mlp.npz"}) {
    f << shared << "," << content_hash(root + "/" + shared) << "\n";
  }
  if (!f) {
    throw std::runtime_error("cannot write " + path);
  }
}

void require_sealed(const Plan & p, const std::string & root, const std::string & day)
{
  std::ifstream f(day_dir(root, day) + "/seal.csv");
  std::string line;
  if (!std::getline(f, line)) {
    throw std::runtime_error(day + " is not sealed: the stage is not finished, nothing is scored");
  }
  std::set<std::string> names;
  while (std::getline(f, line)) {
    const auto comma = line.find(',');
    const std::string name = line.substr(0, comma);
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
          (day == to ? "eval" : cycle == "c3" ? "threshold" : "fit") << '\n';
      }
    }
    if (!f) {
      throw std::runtime_error("cannot write " + root + "/" + manifest);
    }
  }
  phm_bench::EvalConfig cfg;
  cfg.horizon = 100;
  cfg.alpha = 1.0 / (static_cast<double>(p.cycles[2]) + 1.0);
  cfg.ood_threshold = p.latent_limit;
  cfg.threads = threads;
  cfg.bootstrap = 200;  // intervals are not part of the rule
  return phm_bench::evaluate_recordings(phm_bench::load_dataset(root, manifest), cfg);
}

// ---------------------------------------------------------------------------
void write_rehearsal(Plan p, const std::string & root)
{
  // The deployed limit belongs to the latent of the robot's policy. On another
  // policy it alarms all the time, so the rehearsal derives its own.
  p.latent_limit = 0.0;
  fs::create_directories(root);
  write_plan(root, p);
  phm_bench::save_policy(root + "/policy_mlp.npz", phm_bench::synthetic_policy());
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
        std::vector<double> t(ticks);
        for (std::size_t k = 0; k < ticks; ++k) {
          t[k] = 1000.0 * static_cast<double>(i) + static_cast<double>(k) * kTick;
        }
        npy::save_npz(
          path, {
            {"gyro", part(0, 3)}, {"q", part(phm_bench::kQ, kJoints)},
            {"dq", part(phm_bench::kDq, kJoints)}, {"gravity", whole(r.gravity, 1.0)},
            {"cmd", whole(r.cmd, 10.0)}, {"action", whole(r.action, 100.0)},
            {"t", npy::Array::from_doubles(t, {ticks})}});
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
      "\npolicy,synthetic\ncontroller,synthetic\nfirmware,synthetic\nstopped_trials,0\n"
      "events_noted,none\n";
  }
}

}  // namespace phm_stage1
