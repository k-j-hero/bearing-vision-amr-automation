// Gazebo Classic stand-alone regression. No ROS command or hardware interface.
// The arm links replay FK at the physics rate. Only ODE advances the bearing
// after the initial reset. A temporary fixed joint implements Attach/Detach.
#include <gazebo/gazebo.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/physics/Contact.hh>
#include <gazebo/physics/ContactManager.hh>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <string>
#include <vector>

using namespace gazebo;
using ignition::math::Pose3d;
using ignition::math::Vector3d;
using ignition::math::Quaterniond;
using namespace physics;

namespace {
void require(bool ok, const std::string &msg) {
  if (!ok) throw std::runtime_error(msg);
}

Pose3d frame(const double *v) {
  return {{v[0], v[1], v[2]}, Quaterniond(v[3], v[4], v[5], v[6])};
}

struct Replay {
  WorldPtr world;
  ModelPtr bearing;
  LinkPtr fixed;
  JointPtr grasp;
  ContactManager *contacts;
  std::vector<ModelPtr> arm;
  std::map<std::string, Pose3d> occupied;
  std::vector<double> data;
  std::ofstream trace, hits;
  int stride, i = 0, count = 0, lift = 0, release = 0;
  double pickLimit = 0;
  bool attached = false;
  ModelPtr model(const std::string &name) {
    auto m = world->ModelByName(name);
    require(bool(m), "Missing model " + name);
    return m;
  }
  explicit Replay(const std::string &dir) {
    world = loadWorld(dir + "/cell.world");
    require(bool(world) && world->Physics()->GetType() == "ode", "Expected ODE world");
    contacts = world->Physics()->GetContactManager();
    contacts->SetNeverDropContacts(true);
    bearing = model("payload");
    fixed = model("arm_fixed")->GetLink();
    std::ifstream links(dir + "/links");
    std::string name;
    while (links >> name) {
      auto m = model(name);
      arm.push_back(m);
      require(!m->IsStatic() && m->GetLink()->GetKinematic(), "Expected kinematic " + name);
      // No parent-child self-contact between simplified link envelopes.
      for (auto &c : m->GetLink()->GetCollisions()) {
        c->SetCategoryBits(4);
        c->SetCollideBits(GZ_FIXED_COLLIDE | 8);
      }
    }
    require(arm.size() >= 2, "Missing arm links");
    for (auto &c : bearing->GetLink()->GetCollisions()) {
      c->SetCategoryBits(8);
      c->SetCollideBits(GZ_FIXED_COLLIDE | 4);
    }
    stride = (arm.size()+1)*7;
    for (const auto &m : world->Models())
      if (m->GetName().find("prior_") == 0) occupied[m->GetName()] = m->WorldPose();
    std::cout << "Gazebo " << GAZEBO_VERSION << " ode dt=" << world->Physics()->GetMaxStepSize()
              << " models=" << world->ModelCount() << " links=" << arm.size() << std::endl;
  }
  void before() {
    if (i >= count) return;
    const auto *q = data.data()+i*stride;
    for (size_t j=0; j<arm.size(); ++j)
      arm[j]->SetWorldPose(frame(q+7*(j+1)), true, false);
    if (i == lift && bearing->WorldPose().Pos().Distance(frame(q).Pos()) < pickLimit) {
      // Preserve the actual transform at contact. Never centre the part on the TCP.
      grasp = world->Physics()->CreateJoint("fixed", bearing);
      grasp->SetName("print_grasp");
      grasp->Load(fixed, bearing->GetLink(), Pose3d::Zero);
      grasp->Init();
      attached = true;
    }
    if (i == release && attached) {
      grasp->Detach();
      grasp->Fini();
      grasp.reset();
      attached = false;
    }
  }
  void after() {
    if (i >= count) return;
    auto link = bearing->GetLink();
    auto pos = link->WorldPose();
    auto xyz = pos.Pos();
    auto rot = pos.Rot();
    auto vel = link->WorldLinearVel();
    auto omega = link->WorldAngularVel();
    double row[] = {world->SimTime().Double(), xyz.X(), xyz.Y(), xyz.Z(),
                    rot.W(), rot.X(), rot.Y(), rot.Z(), vel.X(), vel.Y(), vel.Z(),
                    omega.X(), omega.Y(), omega.Z(), double(attached),
                    fixed->WorldPose().Pos().Z()};
    trace.write(reinterpret_cast<const char *>(row), sizeof(row));
    for (unsigned j=0; j<contacts->GetContactCount(); ++j) {
      auto *c = contacts->GetContact(j);
      if (!c || !c->count) continue;
      double depth = *std::max_element(c->depths, c->depths+c->count);
      hits << i << ' ' << c->collision1->GetScopedName() << ' '
           << c->collision2->GetScopedName() << ' ' << depth << '\n';
    }
    ++i;
  }
  int run(const std::string &dir) {
    auto start = event::Events::ConnectWorldUpdateBegin([this](const common::UpdateInfo &) {before();});
    auto end = event::Events::ConnectWorldUpdateEnd([this]() {after();});
    std::ifstream jobs(dir+"/jobs");
    std::string id, target;
    double x, y, z;
    int n=0;
    while (jobs >> id >> target >> count >> lift >> release >> x >> y >> z >> pickLimit) {
      require(id.find_first_not_of("0123456789") == std::string::npos, "Invalid run ID");
      require(count > release && release > lift && lift > 0 && count < 100000, "Invalid schedule");
      std::string stem = dir+"/"+id;
      data.resize(count*stride);
      std::ifstream in(stem+".fk", std::ios::binary);
      in.read(reinterpret_cast<char *>(data.data()), data.size()*sizeof(double));
      require(bool(in) && in.peek() == EOF, "FK file length mismatch");
      trace.open(stem+".traj", std::ios::binary);
      hits.open(stem+".contacts");
      require(trace && hits, "Cannot write evidence");
      hits << std::setprecision(10);
      require(occupied.count(target) == 1, "Missing target "+target);
      for (const auto &item : occupied)
        model(item.first)->SetWorldPose(item.first == target ? Pose3d(0,0,-1,0,0,0) : item.second);
      bearing->SetWorldPose({x,y,z,0,0,0});
      bearing->SetLinearVel(Vector3d::Zero);
      bearing->SetAngularVel(Vector3d::Zero);
      bearing->GetLink()->SetEnabled(true);
      i = 0;
      auto initial = world->SimTime();
      world->RunBlocking(count);
      trace.close();
      hits.close();
      double elapsed = (world->SimTime()-initial).Double();
      require(i == count && !attached && std::abs(elapsed-count*world->Physics()->GetMaxStepSize()) < 1e-8
              && trace && hits, "Incomplete replay");
      std::cout << id << " steps=" << i << " end=" << bearing->WorldPose() << std::endl;
      ++n;
    }
    require(n>0 && jobs.eof(), "Invalid input manifest");
    return n;
  }
};
}  // namespace

int main(int argc, char **argv) {
  if (argc != 2 || !setupServer()) return 2;
  int code=0;
  try {
    Replay replay(argv[1]);
    replay.run(argv[1]);
  } catch (const std::exception &e) {
    std::cerr << e.what() << std::endl;
    code=1;
  }
  shutdown();
  return code;
}
