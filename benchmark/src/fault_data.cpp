// Copyright 2026 Yusuf Guenena. MIT License.
// Recordings, the leakage check, fault injection and the synthetic robot.
#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "phm_bench/fault_eval.hpp"
#include "phm_core/npy.hpp"

namespace phm_bench
{

namespace npy = phm_core::npy;
using phm_core::numpy_random::Generator;

namespace
{

Matrix matrix(const std::map<std::string, npy::Array> & z, const std::string & key,
  const std::string & where)
{
  const auto it = z.find(key);
  if (it == z.end() || it->second.shape.size() != 2) {
    throw std::runtime_error(where + ": needs a 2-D array '" + key + "'");
  }
  Matrix m(it->second.shape[0], it->second.shape[1]);
  m.data = it->second.as_doubles();
  return m;
}

npy::Array floats(const Matrix & m)
{
  return npy::Array::from_floats(
    std::vector<float>(m.data.begin(), m.data.end()), {m.rows, m.cols});
}

npy::Array floats(const std::vector<double> & v)
{
  return npy::Array::from_floats(std::vector<float>(v.begin(), v.end()), {v.size()});
}

const char * split_name(Split s)
{
  return s == Split::kFit ? "fit" : s == Split::kThreshold ? "threshold" : "eval";
}

Matrix columns(const Matrix & m, std::size_t first, std::size_t count)
{
  Matrix out(m.rows, count);
  for (std::size_t t = 0; t < m.rows; ++t) {
    std::copy(m.row(t) + first, m.row(t) + first + count, out.row(t));
  }
  return out;
}

}  // namespace

phm_core::SignalLayout sensor_layout()
{
  phm_core::SignalLayout l;
  l.gyro = {0, 1, 2};
  for (std::size_t m = 0; m < kJoints; ++m) {
    l.q.push_back(kQ + m);
    l.dq.push_back(kDq + m);
  }
  l.dt = kTick;
  return l;
}

// ---------------------------------------------------------------------------
// Policy
// ---------------------------------------------------------------------------
std::size_t PolicyMlp::latent_dim() const
{
  std::size_t d = 0;
  for (std::size_t i : latent_layers) {
    d += w.at(i).rows;
  }
  return d;
}

void PolicyMlp::run(const double * obs, double * latent, double * action) const
{
  std::vector<double> h(obs, obs + scale.size());
  for (std::size_t i = 0; i < h.size(); ++i) {
    h[i] *= scale[i];
  }
  std::vector<double> out;
  std::size_t at = 0;
  for (std::size_t l = 0; l < w.size(); ++l) {
    out.assign(w[l].rows, 0.0);
    const bool head = action_head && l + 1 == w.size();
    for (std::size_t i = 0; i < out.size(); ++i) {
      double s = b[l][i];
      const double * row = w[l].row(i);
      for (std::size_t j = 0; j < h.size(); ++j) {
        s += row[j] * h[j];
      }
      out[i] = head || s > 0.0 ? s : std::expm1(s);
    }
    if (std::find(latent_layers.begin(), latent_layers.end(), l) != latent_layers.end()) {
      std::copy(out.begin(), out.end(), latent + at);
      at += out.size();
    }
    h.swap(out);
  }
  if (action != nullptr) {
    std::copy(h.begin(), h.end(), action);
  }
}

LatentRunner::LatentRunner(const PolicyMlp & p)
: by_input_(p), last_(0)
{
  for (std::size_t l : p.latent_layers) {
    last_ = std::max(last_, l);
  }
  for (auto & w : by_input_.w) {
    Matrix t(w.cols, w.rows);
    for (std::size_t i = 0; i < w.rows; ++i) {
      for (std::size_t j = 0; j < w.cols; ++j) {
        t(j, i) = w(i, j);
      }
    }
    w = std::move(t);
  }
}

void LatentRunner::run(const double * obs, double * latent)
{
  const PolicyMlp & p = by_input_;
  h_.assign(obs, obs + p.scale.size());
  for (std::size_t i = 0; i < h_.size(); ++i) {
    h_[i] *= p.scale[i];
  }
  std::size_t at = 0;
  for (std::size_t l = 0; l <= last_ && l < p.w.size(); ++l) {
    out_ = p.b[l];
    const std::size_t units = out_.size();
    double * out = out_.data();
    for (std::size_t j = 0; j < h_.size(); ++j) {
      const double * w = p.w[l].row(j);
      const double x = h_[j];
      for (std::size_t i = 0; i < units; ++i) {
        out[i] += w[i] * x;
      }
    }
    const bool head = p.action_head && l + 1 == p.w.size();
    for (std::size_t i = 0; i < units; ++i) {
      out[i] = head || out[i] > 0.0 ? out[i] : std::expm1(out[i]);
    }
    if (std::find(p.latent_layers.begin(), p.latent_layers.end(), l) != p.latent_layers.end()) {
      std::copy(out_.begin(), out_.end(), latent + at);
      at += units;
    }
    h_.swap(out_);
  }
}

PolicyMlp load_policy(const std::string & path)
{
  const auto z = npy::load_npz(path);
  PolicyMlp p;
  p.q0 = z.at("q0").as_doubles();
  p.scale = z.at("obs_scale").as_doubles();
  for (double v : z.at("latent_layers").as_doubles()) {
    p.latent_layers.push_back(static_cast<std::size_t>(v));
  }
  p.action_head = z.at("action_head").scalar() != 0.0;
  std::size_t in = p.scale.size();
  for (std::size_t i = 0; z.count("w" + std::to_string(i)) > 0; ++i) {
    p.w.push_back(matrix(z, "w" + std::to_string(i), path));
    p.b.push_back(z.at("b" + std::to_string(i)).as_doubles());
    if (p.w.back().cols != in || p.b.back().size() != p.w.back().rows) {
      throw std::runtime_error(path + ": layer " + std::to_string(i) + " has the wrong shape");
    }
    in = p.w.back().rows;
  }
  if (p.q0.size() != kJoints || p.scale.size() != 9 + 3 * kJoints || p.latent_dim() == 0) {
    throw std::runtime_error(path + ": not a 45-input policy with a latent");
  }
  return p;
}

void save_policy(const std::string & path, const PolicyMlp & p)
{
  std::vector<std::pair<std::string, npy::Array>> out{
    {"q0", floats(p.q0)}, {"obs_scale", floats(p.scale)},
    {"latent_layers", floats(std::vector<double>(p.latent_layers.begin(), p.latent_layers.end()))},
    {"action_head", npy::Array::scalar_double(p.action_head ? 1.0 : 0.0)}};
  for (std::size_t i = 0; i < p.w.size(); ++i) {
    out.emplace_back("w" + std::to_string(i), floats(p.w[i]));
    out.emplace_back("b" + std::to_string(i), floats(p.b[i]));
  }
  npy::save_npz(path, out);
}

// ---------------------------------------------------------------------------
// Datasets
// ---------------------------------------------------------------------------
Dataset load_dataset(const std::string & dir, const std::string & manifest)
{
  Dataset d;
  d.policy = load_policy(dir + "/policy_mlp.npz");
  std::ifstream f(dir + "/" + manifest);
  std::string line;
  if (!f || !std::getline(f, line) || line.rfind("file,session,split", 0) != 0) {
    throw std::runtime_error(dir + "/" + manifest + ": expected header file,session,split");
  }
  while (std::getline(f, line)) {
    if (line.empty()) {
      continue;
    }
    std::istringstream s(line);
    std::string split;
    RobotRecording r;
    std::getline(s, r.name, ',');
    std::getline(s, r.session, ',');
    std::getline(s, split);
    if (r.session.empty() || (split != "fit" && split != "threshold" && split != "eval")) {
      throw std::runtime_error("bad manifest line: " + line);
    }
    r.split = split == "fit" ? Split::kFit : split == "threshold" ? Split::kThreshold :
      Split::kEval;
    const auto z = npy::load_npz(dir + "/" + r.name);
    const Matrix gyro = matrix(z, "gyro", r.name);
    const Matrix q = matrix(z, "q", r.name);
    const Matrix dq = matrix(z, "dq", r.name);
    r.gravity = matrix(z, "gravity", r.name);
    r.cmd = matrix(z, "cmd", r.name);
    r.action = matrix(z, "action", r.name);
    const std::size_t n = gyro.rows;
    if (gyro.cols != 3 || q.cols != kJoints || dq.cols != kJoints || r.gravity.cols != 3 ||
      r.cmd.cols != 3 || r.action.cols != kJoints || q.rows != n || dq.rows != n ||
      r.gravity.rows != n || r.cmd.rows != n || r.action.rows != n)
    {
      throw std::runtime_error(r.name + ": array shapes do not match");
    }
    r.x = Matrix(n, kSensors);
    for (std::size_t t = 0; t < n; ++t) {
      std::copy(gyro.row(t), gyro.row(t) + 3, r.x.row(t));
      std::copy(q.row(t), q.row(t) + kJoints, r.x.row(t) + kQ);
      std::copy(dq.row(t), dq.row(t) + kJoints, r.x.row(t) + kDq);
    }
    d.recordings.push_back(std::move(r));
  }
  check_no_leakage(d.recordings);
  return d;
}

void save_dataset(const std::string & dir, const Dataset & d)
{
  check_no_leakage(d.recordings);
  save_policy(dir + "/policy_mlp.npz", d.policy);
  std::ofstream f(dir + "/manifest.csv");
  f << "file,session,split\n";
  for (const auto & r : d.recordings) {
    npy::save_npz(
      dir + "/" + r.name, {
        {"gyro", floats(columns(r.x, 0, 3))}, {"q", floats(columns(r.x, kQ, kJoints))},
        {"dq", floats(columns(r.x, kDq, kJoints))}, {"gravity", floats(r.gravity)},
        {"cmd", floats(r.cmd)}, {"action", floats(r.action)}});
    f << r.name << ',' << r.session << ',' << split_name(r.split) << '\n';
  }
  if (!f) {
    throw std::runtime_error("cannot write " + dir + "/manifest.csv");
  }
}

void check_no_leakage(const std::vector<RobotRecording> & recordings)
{
  std::set<std::string> names;
  std::map<std::string, Split> session;
  struct Origin
  {
    Split split;
    const RobotRecording * rec;
  };
  std::unordered_map<uint64_t, Origin> rows;
  for (const auto & r : recordings) {
    if (!names.insert(r.name).second) {
      throw std::runtime_error("leakage: recording " + r.name + " is listed twice");
    }
    const auto [it, fresh] = session.emplace(r.session, r.split);
    if (!fresh && it->second != r.split) {
      throw std::runtime_error(
              "leakage: session " + r.session + " is in both " + split_name(it->second) +
              " and " + split_name(r.split));
    }
    // 27 independent noisy channels never repeat exactly by chance, so shared
    // rows mean the same data entered two splits under different names.
    std::size_t shared = 0;
    for (std::size_t t = 0; t < r.x.rows; ++t) {
      uint64_t h = 1469598103934665603ull;
      for (std::size_t j = 0; j < r.x.cols; ++j) {
        const float v = static_cast<float>(r.x(t, j));
        uint32_t bits;
        std::memcpy(&bits, &v, sizeof(bits));
        h = (h ^ bits) * 1099511628211ull;
        h ^= h >> 29;
      }
      const auto [row, first] = rows.emplace(h, Origin{r.split, &r});
      if (!first && row->second.split != r.split && ++shared >= 5) {
        throw std::runtime_error(
                "leakage: " + r.name + " (" + split_name(r.split) + ") repeats data from " +
                row->second.rec->name + " (" + split_name(row->second.split) + ")");
      }
    }
  }
}

phm_core::StreamRecording to_stream(const RobotRecording & r, const PolicyMlp & p)
{
  phm_core::StreamRecording s;
  s.group = r.session;
  s.x = r.x;
  s.a = r.action;
  s.z = Matrix(r.x.rows, p.latent_dim());
  std::vector<double> obs(9 + 3 * kJoints);
  LatentRunner latent(p);
  std::size_t since_moving = kSettle;
  for (std::size_t t = 0; t < r.x.rows; ++t) {
    const double * c = r.cmd.row(t);
    since_moving = std::any_of(c, c + 3, [](double v) {return v != 0.0;}) ? 0 : since_moving + 1;
    s.mode.push_back(since_moving < kSettle ? 1 : 0);
    const double * x = r.x.row(t);
    std::copy(x, x + 3, obs.begin());
    std::copy(r.gravity.row(t), r.gravity.row(t) + 3, obs.begin() + 3);
    std::copy(r.cmd.row(t), r.cmd.row(t) + 3, obs.begin() + 6);
    for (std::size_t m = 0; m < kJoints; ++m) {
      obs[9 + m] = x[kQ + m] - p.q0[m];
      obs[21 + m] = x[kDq + m];
      obs[33 + m] = t > 0 ? r.action(t - 1, m) : 0.0;
    }
    latent.run(obs.data(), s.z.row(t));
  }
  return s;
}

// ---------------------------------------------------------------------------
// Faults
// ---------------------------------------------------------------------------
const std::vector<FaultSpec> & fault_specs()
{
  static const std::vector<FaultSpec> specs = {
    {"freeze_all", "exact hold", {1}, true, false},
    {"gyro_freeze", "exact hold", {1}, true, false},
    {"joint_freeze", "exact hold", {1}, true, false},
    {"intermittent_freeze", "ticks held of every 25", {2, 4, 8, 12, 18}, false, false},
    {"gyro_drift", "rad/s per s, one axis", {0.02, 0.05, 0.1, 0.3, 1.0}, false, false},
    {"gyro_bias", "rad/s step, one axis", {0.05, 0.1, 0.2, 0.5, 1.0}, false, false},
    {"encoder_drift", "rad/s, q and dq agree", {0.01, 0.03, 0.1, 0.3, 1.0}, false, false},
    {"position_drift", "rad/s, q only", {0.01, 0.03, 0.1, 0.3, 1.0}, false, false},
    {"gyro_clip", "rad/s limit, all axes", {0.5, 0.3, 0.2, 0.1, 0.05}, false, false},
    {"dq_clip", "rad/s limit, one joint", {5.0, 3.0, 2.0, 1.0, 0.5}, false, false},
    {"gyro_spike", "rad/s, one tick, 2 per s", {0.5, 1.0, 2.0, 5.0, 10.0}, false, false},
    {"joint_spike", "rad on q, one tick, 2 per s", {0.02, 0.05, 0.1, 0.2, 0.5}, false, false},
    {"gyro_noisy_hold", "rad/s noise on a held gyro", {0.002, 0.005, 0.01, 0.03, 0.1}, false,
      false},
    {"joint_noisy_hold", "rad noise on a held q, dq near 0", {0.0002, 0.0005, 0.001, 0.003, 0.01},
      false, false},
    {"sensor_delay", "ticks, all sensors", {1, 2, 3, 5, 8}, false, false},
    {"motor_weak", "torque scale, one joint", {0.8, 0.6, 0.4, 0.2, 0.0}, false, true},
  };
  return specs;
}

FaultInjector::FaultInjector(
  const std::string & fault, double severity, std::size_t onset, uint64_t seed)
: fault_(fault), severity_(severity), onset_(onset), rng_(seed)
{
  const auto & specs = fault_specs();
  if (std::none_of(
      specs.begin(), specs.end(), [&](const FaultSpec & s) {return s.name == fault;}))
  {
    throw std::invalid_argument("unknown fault " + fault);
  }
  axis_ = std::min<std::size_t>(2, static_cast<std::size_t>(rng_.random() * 3.0));
  joint_ = std::min<std::size_t>(kJoints - 1, static_cast<std::size_t>(rng_.random() * kJoints));
  sign_ = rng_.random() < 0.5 ? -1.0 : 1.0;
}

void FaultInjector::apply(std::size_t t, double * x)
{
  std::array<double, kSensors> in;
  std::copy(x, x + kSensors, in.begin());
  if (fault_ == "sensor_delay") {
    history_.push_back(in);
  }
  // Draw per tick regardless of severity, so event times stay paired.
  const double event = rng_.random();
  const double n1 = rng_.standard_normal();
  const double n2 = rng_.standard_normal();
  const double n3 = rng_.standard_normal();
  if (t < onset_) {
    return;
  }
  const std::size_t k = t - onset_;
  const double sec = static_cast<double>(k) * kTick;
  const std::size_t q = kQ + joint_;
  const std::size_t dq = kDq + joint_;
  if (k == 0) {
    held_ = in;
  }
  if (fault_ == "freeze_all") {
    std::copy(held_.begin(), held_.end(), x);
  } else if (fault_ == "gyro_freeze") {
    std::copy(held_.begin(), held_.begin() + 3, x);
  } else if (fault_ == "joint_freeze") {
    x[q] = held_[q];
    x[dq] = held_[dq];
  } else if (fault_ == "intermittent_freeze") {
    if (k % 25 == 0) {
      held_ = in;
    }
    if (static_cast<double>(k % 25) <= severity_) {
      std::copy(held_.begin(), held_.end(), x);
    }
  } else if (fault_ == "gyro_drift") {
    x[axis_] += sign_ * severity_ * sec;
  } else if (fault_ == "gyro_bias") {
    x[axis_] += sign_ * severity_;
  } else if (fault_ == "encoder_drift") {
    x[q] += sign_ * severity_ * sec;
    x[dq] += sign_ * severity_;
  } else if (fault_ == "position_drift") {
    x[q] += sign_ * severity_ * sec;
  } else if (fault_ == "gyro_clip") {
    for (std::size_t i = 0; i < 3; ++i) {
      x[i] = std::max(-severity_, std::min(severity_, x[i]));
    }
  } else if (fault_ == "dq_clip") {
    x[dq] = std::max(-severity_, std::min(severity_, x[dq]));
  } else if (fault_ == "gyro_spike" || fault_ == "joint_spike") {
    if (k == 0 || event < 2.0 * kTick) {
      x[fault_ == "gyro_spike" ? axis_ : q] += (event < kTick ? -sign_ : sign_) * severity_;
    }
  } else if (fault_ == "gyro_noisy_hold") {
    x[0] = held_[0] + severity_ * n1;
    x[1] = held_[1] + severity_ * n2;
    x[2] = held_[2] + severity_ * n3;
  } else if (fault_ == "joint_noisy_hold") {
    x[q] = held_[q] + severity_ * n1;
    x[dq] = 20.0 * severity_ * n2;
  } else if (fault_ == "sensor_delay") {
    const std::size_t lag = static_cast<std::size_t>(severity_);
    const auto & old = history_[history_.size() > lag ? history_.size() - 1 - lag : 0];
    std::copy(old.begin(), old.end(), x);
  } else if (fault_ == "motor_weak") {
    active_ = true;
  }
  for (std::size_t j = 0; j < kSensors; ++j) {
    active_ = active_ || x[j] != in[j];
  }
}

double FaultInjector::torque_scale(std::size_t t, std::size_t m) const
{
  return fault_ == "motor_weak" && t >= onset_ && m == joint_ ? severity_ : 1.0;
}

// ---------------------------------------------------------------------------
// Synthetic robot
// ---------------------------------------------------------------------------
namespace
{

const std::array<double, kJoints> kStand = {
  0.1, -0.1, 0.1, -0.1, 0.8, 0.8, 1.0, 1.0, -1.5, -1.5, -1.5, -1.5};
constexpr double kPi = 3.141592653589793;

}  // namespace

PolicyMlp synthetic_policy()
{
  PolicyMlp p;
  p.q0.assign(kStand.begin(), kStand.end());
  p.scale.assign(9 + 3 * kJoints, 1.0);
  std::fill(p.scale.begin(), p.scale.begin() + 3, 0.2);
  std::fill(p.scale.begin() + 21, p.scale.begin() + 33, 0.05);
  // Everything is rounded to float so a saved copy is the same policy.
  const auto to_float = [](double v) {return static_cast<double>(static_cast<float>(v));};
  std::transform(p.q0.begin(), p.q0.end(), p.q0.begin(), to_float);
  std::transform(p.scale.begin(), p.scale.end(), p.scale.begin(), to_float);
  Generator g(20261221);
  std::size_t in = p.scale.size();
  for (std::size_t out : {std::size_t{64}, std::size_t{32}}) {
    Matrix w(out, in);
    for (double & v : w.data) {
      v = to_float(g.standard_normal() / std::sqrt(static_cast<double>(in)) * 1.5);
    }
    std::vector<double> b(out);
    for (double & v : b) {
      v = to_float(0.2 * g.standard_normal());
    }
    p.w.push_back(std::move(w));
    p.b.push_back(std::move(b));
    in = out;
  }
  p.latent_layers = {0, 1};
  return p;
}

SyntheticSession simulate_session(uint64_t seed, std::size_t ticks, FaultInjector * fault)
{
  // Two streams: session parameters and command profile, then per-tick noise,
  // so a fault never shifts the draws of its fault-free twin.
  Generator par(2 * seed);
  Generator rng(2 * seed + 1);
  const auto uniform = [&par](double lo, double hi) {return lo + (hi - lo) * par.random();};

  const double kp = uniform(22.0, 30.0);
  const double kd = uniform(0.5, 0.9);
  const double inertia = uniform(0.035, 0.055);
  const double coulomb = uniform(0.1, 0.35);
  const double load = uniform(0.8, 1.6);
  const double gait_hz = uniform(1.7, 2.4);
  const double stride = uniform(0.8, 1.2);
  const double impact = uniform(0.6, 1.4);
  const double gyro_noise = uniform(0.006, 0.015);
  std::array<double, 3> gyro_bias;
  for (double & v : gyro_bias) {
    v = 0.008 * par.standard_normal();
  }
  std::array<double, kJoints> offset;  // joint zero offsets
  for (double & v : offset) {
    v = 0.01 * par.standard_normal();
  }

  SyntheticSession out;
  RobotRecording & r = out.recording;
  r.session = "synthetic_" + std::to_string(seed);
  r.name = r.session + ".npz";
  r.x = Matrix(ticks, kSensors);
  r.gravity = Matrix(ticks, 3);
  r.cmd = Matrix(ticks, 3);
  r.action = Matrix(ticks, kJoints);

  // Command profile: 2 to 8 s segments of standing, walking and turning.
  std::array<double, 3> cmd{};
  std::size_t segment_end = static_cast<std::size_t>(uniform(2.0, 5.0) / kTick);

  std::array<double, kJoints> q = kStand;
  std::array<double, kJoints> v{};
  std::array<double, kJoints> target = kStand;
  std::array<double, 3> w{};      // body rates
  std::array<double, 3> tilt{};   // roll, pitch, yaw
  std::array<double, 3> last_gyro{};
  std::array<double, kSensors> last_msg{};
  double phase = uniform(0.0, 1.0);
  double drive = 0.0;             // 0 standing, 1 walking; the gait fades in and out
  double push = 0.0;

  for (std::size_t t = 0; t < ticks; ++t) {
    if (t == segment_end) {
      const double kind = par.random();
      cmd = {0.0, 0.0, 0.0};
      if (kind < 0.35) {
        cmd[0] = uniform(0.2, 0.6);
      } else if (kind < 0.5) {
        cmd[0] = uniform(-0.4, -0.2);
      } else if (kind < 0.7) {
        cmd[0] = uniform(0.0, 0.4);
        cmd[2] = uniform(-0.8, 0.8);
      }
      segment_end += static_cast<std::size_t>(uniform(2.0, 8.0) / kTick);
    }
    const double speed = std::abs(cmd[0]) + 0.5 * std::abs(cmd[2]);

    // Physics at 500 Hz. The loop period jitters and is sometimes late.
    double steps = 10.0 + std::round(0.6 * rng.standard_normal());
    if (rng.random() < 0.01) {
      steps += std::round(1.0 + 6.0 * rng.random());
    }
    if (rng.random() < 0.0006) {
      push = 2.5 * rng.standard_normal();  // someone or something nudges the body
    }
    for (int s = 0; s < static_cast<int>(steps); ++s) {
      const double h = 0.002;
      double kick = 0.0;
      for (std::size_t m = 0; m < kJoints; ++m) {
        const std::size_t leg = m % 4;
        const std::size_t type = m / 4;  // hip, thigh, calf
        const double leg_phase = phase + (leg == 0 || leg == 3 ? 0.0 : 0.5);
        const bool stance = drive < 0.05 || std::sin(2.0 * kPi * leg_phase) < 0.0;
        const double carried = load * (type == 0 ? 0.25 : type == 1 ? 0.6 : -1.0) *
          (stance ? 1.0 : 0.15) * (1.0 + 0.1 * tilt[1] + push * 0.05);
        const double scale = fault != nullptr ? fault->torque_scale(t, m) : 1.0;
        const double motor = std::max(-23.0, std::min(23.0, kp * (target[m] - q[m]) - kd * v[m]));
        const double acc =
          (scale * motor - coulomb * std::tanh(v[m] / 0.05) - carried) / inertia;
        v[m] += h * acc;
        q[m] += h * v[m];
        kick += (leg % 2 == 0 ? 1.0 : -1.0) * (stance ? 1.0 : 0.0) * v[m] * 0.02;
      }
      const double before = phase;
      phase += h * gait_hz * drive;
      if (std::floor(2.0 * phase) != std::floor(2.0 * before)) {
        // Two feet land: a short, randomly sized impulse on the body.
        w[0] += impact * 0.30 * rng.standard_normal();
        w[1] += impact * (0.12 + 0.20 * rng.standard_normal());
        w[2] += impact * 0.12 * rng.standard_normal();
      }
      w[0] += h * (-90.0 * tilt[0] - 9.0 * w[0] + 25.0 * kick + push);
      w[1] += h * (-90.0 * tilt[1] - 9.0 * w[1] + 15.0 * kick);
      w[2] += h * (8.0 * (drive * cmd[2] - w[2]));
      push *= 0.995;
      for (std::size_t i = 0; i < 3; ++i) {
        tilt[i] += h * w[i];
      }
      drive += h * 4.0 * ((speed > 0.0 ? 1.0 : 0.0) - drive);
    }

    // Sensor message: noise, bias that wanders slowly, quantization, and a
    // rare message that repeats because nothing new arrived.
    double * x = r.x.row(t);
    for (std::size_t i = 0; i < 3; ++i) {
      gyro_bias[i] += 2e-5 * rng.standard_normal();
      const double raw = w[i] + gyro_bias[i] + gyro_noise * rng.standard_normal();
      last_gyro[i] += 0.8 * (raw - last_gyro[i]);
      x[i] = std::round(last_gyro[i] / 0.001065) * 0.001065;
    }
    for (std::size_t m = 0; m < kJoints; ++m) {
      x[kQ + m] = std::round((q[m] + offset[m] + 3e-4 * rng.standard_normal()) / 1e-4) * 1e-4;
      x[kDq + m] = std::round((v[m] + 0.04 * rng.standard_normal()) / 0.00388) * 0.00388;
    }
    if (rng.random() < 0.002 && t > 0) {
      std::copy(last_msg.begin(), last_msg.end(), x);
    }
    std::copy(x, x + kSensors, last_msg.begin());
    if (fault != nullptr) {
      fault->apply(t, x);
    }
    for (std::size_t j = 0; j < kSensors; ++j) {
      x[j] = static_cast<float>(x[j]);
    }
    r.gravity(t, 0) = static_cast<float>(std::sin(tilt[1]));
    r.gravity(t, 1) = static_cast<float>(-std::sin(tilt[0]));
    r.gravity(t, 2) = static_cast<float>(-std::cos(tilt[0]) * std::cos(tilt[1]));
    std::transform(
      cmd.begin(), cmd.end(), r.cmd.row(t), [](double c) {return static_cast<float>(c);});

    // Policy: a gait around the stand pose with feedback from what it reads.
    for (std::size_t m = 0; m < kJoints; ++m) {
      const std::size_t leg = m % 4;
      const std::size_t type = m / 4;
      const double leg_phase = 2.0 * kPi * (phase + (leg == 0 || leg == 3 ? 0.0 : 0.5));
      const double swing = std::max(0.0, std::sin(leg_phase));
      const double side = leg % 2 == 0 ? 1.0 : -1.0;
      double goal = kStand[m];
      if (type == 0) {
        goal += drive * 0.08 * cmd[2] * std::cos(leg_phase) + 0.05 * side * x[0];
      } else if (type == 1) {
        goal += drive * stride * (0.35 * cmd[0] + 0.15 * side * cmd[2]) * std::cos(leg_phase) +
          drive * 0.14 * swing + 0.06 * x[1];
      } else {
        goal -= drive * 0.25 * swing;
      }
      goal += 0.25 * (goal - x[kQ + m]) - 0.006 * x[kDq + m];
      const double previous = t > 0 ? r.action(t - 1, m) : 0.0;
      const double a = 0.3 * previous + 0.7 * (goal - kStand[m]) / 0.25;
      r.action(t, m) = static_cast<float>(std::max(-8.0, std::min(8.0, a)));
      target[m] = kStand[m] + 0.25 * r.action(t, m);
    }
  }
  out.fault_active = fault != nullptr && fault->active();
  return out;
}

}  // namespace phm_bench
