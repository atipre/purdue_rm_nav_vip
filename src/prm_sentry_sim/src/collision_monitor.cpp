// SPDX-License-Identifier: Apache-2.0
// Evaluation only: requests contact feedback; never modifies forces, TF or commands.
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <ignition/common/Console.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Conversions.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/Collision.hh>
#include <ignition/gazebo/components/ContactSensorData.hh>
#include <ignition/gazebo/components/ParentEntity.hh>
#include <ignition/msgs/param.pb.h>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>
#include "prm_sentry_sim/contact_counter.hpp"
#include "prm_sentry_sim/contact_entities.hpp"

namespace prm_sentry_sim
{
namespace gz = ignition::gazebo;
namespace
{
std::string csv_string(const std::string & input)
{
  std::string result = "\"";
  for (char c : input) {result += c == '"' ? "\"\"" : std::string(1, c);}
  return result+'"';
}
std::set<std::string> elements(const std::shared_ptr<const sdf::Element> & sdf, const std::string & key)
{
  std::set<std::string> result;
  if (sdf->HasElement(key)) {
    auto item = sdf->Clone()->GetElement(key);
    while (item) {
      if (!result.insert(item->Get<std::string>()).second) {throw std::invalid_argument("Duplicate "+key);}
      item = item->GetNextElement(key);
    }
  }
  if (result.empty()) {throw std::invalid_argument("Missing "+key);}
  return result;
}
}  // namespace

class CollisionMonitor : public gz::System, public gz::ISystemConfigure,
  public gz::ISystemPreUpdate, public gz::ISystemPostUpdate
{
public:
  ~CollisionMonitor() override
  {
    if (!csv_) {return;}
    try {
      const bool flushed = std::fflush(csv_.get()) == 0 && !std::ferror(csv_.get());
      File summary_file(std::fopen((path_.string()+".json").c_str(), "wx"), &std::fclose);
      if (!summary_file) {throw std::runtime_error("Cannot exclusively create collision summary");}
      std::ostringstream summary;
      const bool measured = counter_.ready() && configuration_complete_ && epoch_ == 0 && flushed;
      summary << "{\n  \"method\": \"Fortress physics robot-wide contact episodes; 0.1 s separation\",\n"
        << "  \"run_id\": \"" << run_id_ << "\",\n  \"clock_epochs\": " << epoch_+1
        << ",\n  \"measurement_ready\": " << (measured ? "true" : "false")
        << ",\n  \"collisions\": " << (measured ? std::to_string(counter_.episodes) : "null")
        << ",\n  \"observed_episodes\": " << counter_.episodes
        << ",\n  \"observed_steps\": " << counter_.observed_steps
        << ",\n  \"normal_ground_steps\": " << counter_.normal_ground_steps
        << ",\n  \"self_contact_steps\": " << counter_.self_steps
        << ",\n  \"invalid_contacts\": " << counter_.invalid_contacts
        << ",\n  \"contact_seconds\": " << std::setprecision(12) << counter_.contact_ns*1e-9 << "\n}\n";
      const auto output = summary.str();
      if (std::fwrite(output.data(), 1, output.size(), summary_file.get()) != output.size() ||
          std::fflush(summary_file.get()) != 0) {ignerr << "Cannot write collision summary\n";}
    } catch (const std::exception & e) {ignerr << "Collision summary: " << e.what() << '\n';}
  }
  void Configure(const gz::Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
    gz::EntityComponentManager &, gz::EventManager &) override
  {
    model_ = entity;
    expected_ = elements(sdf, "robot_collision");
    supports_ = elements(sdf, "support_collision");
    if (!std::includes(expected_.begin(), expected_.end(), supports_.begin(), supports_.end())) {
      throw std::invalid_argument("Ground supports must be monitored robot collisions");
    }
    ground_ = sdf->Get<std::string>("ground_collision");
    world_ = sdf->Get<std::string>("world_name");
    profile_ = sdf->Get<std::string>("profile_name");
    run_id_ = std::to_string(std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count());
    publisher_ = node_.Advertise<ignition::msgs::Param>("/sim/collision/status");
    if (!publisher_) {throw std::runtime_error("Cannot advertise collision status");}
    const auto directory = sdf->Get<std::string>("output_directory", "").first;
    if (!directory.empty()) {
      std::filesystem::create_directories(directory);
      path_ = std::filesystem::path(directory)/("collisions_"+run_id_);
      csv_.reset(std::fopen((path_.string()+".csv").c_str(), "wx"));
      if (!csv_) {throw std::runtime_error("Cannot create collision evidence CSV");}
      if (std::fputs("epoch,simulation_seconds,ready,episodes,raw_obstacle_pairs,active,observed_steps,normal_ground_steps,self_contact_steps,invalid_contacts,contact_seconds,last_robot_collision,last_other_collision\n", csv_.get()) < 0 ||
          std::fflush(csv_.get()) != 0) {throw std::runtime_error("Cannot write collision CSV header");}
      ignmsg << "Collision evidence CSV: " << path_.string()+".csv" << '\n';
    }
  }
  void PreUpdate(const gz::UpdateInfo & info, gz::EntityComponentManager & ecm) override
  {
    if (info.simTime < last_sim_time_) {
      ++epoch_; counter_ = ContactCounter(); last_publish_ns_ = -1;
      last_robot_.clear(); last_other_.clear();
      ignwarn << "Collision monitor clock reset: new epoch; restart for independent trials\n";
    }
    last_sim_time_ = info.simTime;
    auto registry = request_contact_feedback(model_, ground_, supports_, ecm);
    identities_ = std::move(registry.identities);
    configuration_complete_ = registry.ground_found && registry.robot_shapes == expected_;
    if (!configuration_complete_ && counter_.observed_steps > 0) {counter_.fault = true;}
  }
  void PostUpdate(const gz::UpdateInfo & info, const gz::EntityComponentManager & ecm) override
  {
    const auto stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    const auto dt = std::chrono::duration_cast<std::chrono::nanoseconds>(info.dt).count();
    if (info.paused || stamp <= 0 || dt <= 0) {return;}
    std::vector<ContactPair> pairs;
    bool complete = configuration_complete_;
    for (const auto & [entity, id] : identities_) {
      if (!id.robot) {continue;}
      const auto * component = ecm.Component<gz::components::ContactSensorData>(entity);
      if (!component) {complete = false; continue;}
      for (const auto & contact : component->Data().contact()) {
        pairs.emplace_back(contact.collision1().id(), contact.collision2().id());
      }
    }
    ContactObservation observed;
    if (complete) {
      try {observed = counter_.observe(stamp, dt, pairs, identities_);}
      catch (const std::invalid_argument & e) {
        counter_.fault = true; ignerr << "Invalid collision observation: " << e.what() << '\n';
      }
      if (!observed.obstacles.empty()) {
        const auto pair = *observed.obstacles.begin();
        const auto & a = identities_.at(pair.first); const auto & b = identities_.at(pair.second);
        last_robot_ = a.robot ? a.name : b.name; last_other_ = a.robot ? b.name : a.name;
      }
    } else if (counter_.observed_steps > 0) {counter_.fault = true;}
    if (last_publish_ns_ >= 0 && stamp-last_publish_ns_ < 50000000 && !observed.new_episode) {return;}
    last_publish_ns_ = stamp;
    const bool ready = complete && counter_.ready();
    if (csv_) {
      std::ostringstream row;
      row << epoch_ << ',' << std::fixed << std::setprecision(9) << stamp*1e-9 << ',' << ready << ','
        << counter_.episodes << ',' << observed.obstacles.size() << ',' << counter_.active(stamp) << ','
        << counter_.observed_steps << ',' << counter_.normal_ground_steps << ',' << counter_.self_steps << ','
        << counter_.invalid_contacts << ',' << counter_.contact_ns*1e-9 << ','
        << csv_string(last_robot_) << ',' << csv_string(last_other_) << '\n';
      const auto output = row.str();
      // At most 20 Hz plus onsets; preserve evidence on abnormal exit.
      if (std::fwrite(output.data(), 1, output.size(), csv_.get()) != output.size() ||
          std::fflush(csv_.get()) != 0) {counter_.fault = true; ignerr << "Collision evidence write failed\n";}
    }
    ignition::msgs::Param status;
    status.mutable_header()->mutable_stamp()->CopyFrom(gz::convert<ignition::msgs::Time>(info.simTime));
    auto & params = *status.mutable_params();
    auto integer = [&](const std::string & key, uint64_t value) {
      auto & p = params[key]; p.set_type(ignition::msgs::Any::INT32);
      if (value > static_cast<uint64_t>(std::numeric_limits<int32_t>::max())) {counter_.fault = true; value = 0;}
      p.set_int_value(static_cast<int32_t>(value));
    };
    auto boolean = [&](const std::string & key, bool value) {
      auto & p = params[key]; p.set_type(ignition::msgs::Any::BOOLEAN); p.set_bool_value(value);
    };
    auto string = [&](const std::string & key, const std::string & value) {
      auto & p = params[key]; p.set_type(ignition::msgs::Any::STRING); p.set_string_value(value);
    };
    auto real = [&](const std::string & key, double value) {
      auto & p = params[key]; p.set_type(ignition::msgs::Any::DOUBLE); p.set_double_value(value);
    };
    integer("schema_version", 1); integer("epoch", epoch_); integer("episodes", counter_.episodes);
    integer("observed_steps", counter_.observed_steps); integer("normal_ground_steps", counter_.normal_ground_steps);
    integer("self_contact_steps", counter_.self_steps); integer("invalid_contacts", counter_.invalid_contacts);
    integer("expected_collisions", expected_.size());
    integer("monitored_collisions", std::count_if(identities_.begin(), identities_.end(),
      [](const auto & item) {return item.second.robot;}));
    string("run_id", run_id_); string("world", world_); string("profile", profile_);
    string("last_robot_collision", last_robot_); string("last_other_collision", last_other_);
    real("contact_seconds", counter_.contact_ns*1e-9); real("episode_separation_seconds", .1);
    boolean("active", counter_.active(stamp)); boolean("ground_contact_seen", counter_.ground_seen);
    boolean("ready", ready && !counter_.fault);
    publisher_.Publish(status);
  }
private:
  gz::Entity model_{gz::kNullEntity};
  ContactCounter counter_;
  std::map<uint64_t, CollisionIdentity> identities_;
  std::set<std::string> expected_, supports_;
  std::string ground_, world_, profile_, run_id_, last_robot_, last_other_;
  std::filesystem::path path_;
  using File = std::unique_ptr<FILE, int (*)(FILE *)>;
  File csv_{nullptr, &std::fclose};
  bool configuration_complete_{false};
  uint64_t epoch_{0};
  int64_t last_publish_ns_{-1};
  std::chrono::steady_clock::duration last_sim_time_{0};
  ignition::transport::Node::Publisher publisher_;
  ignition::transport::Node node_;
};
}  // namespace prm_sentry_sim
IGNITION_ADD_PLUGIN(prm_sentry_sim::CollisionMonitor, ignition::gazebo::System,
  prm_sentry_sim::CollisionMonitor::ISystemConfigure,
  prm_sentry_sim::CollisionMonitor::ISystemPreUpdate,
  prm_sentry_sim::CollisionMonitor::ISystemPostUpdate)
IGNITION_ADD_PLUGIN_ALIAS(prm_sentry_sim::CollisionMonitor, "prm_sentry_sim::CollisionMonitor")
