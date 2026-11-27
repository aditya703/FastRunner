// FastRunnerSprings: the passive springs and tendons that act across the leg
// joints. Every spring is modelled the same way (the paper's Eq. 1):
//
//   x     = sum_i arm_i * (q_i - offset_i)     stretch, from the joint angles
//   F     = k(x) * x + b * xdot                piecewise-linear stiffness + damping
//   tau_i = -F * arm_i                         torque on every joint it crosses
//
// tau_i = -F * dx/dq_i is the virtual-work rule: the spring stores and returns
// energy and never creates it, whichever joints it spans. arm_i is the
// spring's lever arm about joint i, so a single-joint spring has a rotary
// stiffness of k * arm^2.
//
// A spring that runs between two links across several joints (like the
// extensors, body -> tibia across the hip and knee) can instead be given its
// real attachment points. Its stretch then comes from the geometry, which is
// the paper's "non-linear elongation", and the force is applied at the two
// points along the line between them, so every joint in between gets exactly
// the torque the real spring would give:
//
//   x     = |p_b - p_a| - rest_length         (points in each link's frame)
//   xdot  = (v_b - v_a) . u                   u = unit vector from a to b
//   +F*u on link_a at point_a, -F*u on link_b at point_b   (F > 0 pulls them together)
//
// x > 0 means the spring is loaded. A unilateral spring (a cable, or a spring
// that only pushes) gives no force for x <= 0 and its force never changes sign.
// A spring can be gated on contact: it then acts only while one of the listed
// links touches something (stance) and is slack otherwise (swing).
//
//   <plugin filename="FastRunnerSprings" name="fastrunner::FastRunnerSprings">
//     <log_file>logs/springs.csv</log_file>    <!-- optional CSV, one row per step -->
//     <print_every>500</print_every>           <!-- steps between printouts; 0 = off -->
//     <spring name="A_left">
//       <joint name="left_knee" arm="0.075" offset="0"/>  <!-- m, rad; repeat per joint -->
//       <stage k="40000" up_to="0.015"/>       <!-- N/m while x <= 0.015 m -->
//       <stage k="116500"/>                    <!-- N/m beyond; last stage has no up_to -->
//       <damping>1500</damping>                <!-- N*s/m -->
//       <max_force>3500</max_force>            <!-- N; 0 or absent = no cap -->
//       <unilateral>true</unilateral>
//       <contact_link>left_toe1</contact_link> <!-- repeat; none = always active -->
//       <release_delay>0.02</release_delay>    <!-- s the gate stays on after contact ends -->
//       <draw link_a="left_femur" point_a="-0.06 0 0.0105"
//             link_b="left_tibia" point_b="-0.07 0 -0.0105"
//             radius="0.006" full_scale="3500"/>  <!-- optional, see below -->
//     </spring>
//     <spring name="C_left">                   <!-- a two-point spring -->
//       <attach link_a="torso" point_a="0.1 -0.1 -0.126"
//               link_b="left_tibia" point_b="-0.08 0 0"/>
//       <slack>0</slack>          <!-- m; rest length = start-pose length + slack -->
//       <!-- or <rest_length>0.25</rest_length> to give it directly -->
//       <stage .../> <damping/> <unilateral/> ... as above
//     </spring>
//   </plugin>
//
// Seeing the springs in the GUI (both off when their rate is 0):
//   <draw_rate>30</draw_rate>        Hz of sim time. Each spring with a <draw>
//       (and each two-point spring, between its attachments) is drawn as a
//       cylinder between two points (each in its link's frame), sent to the
//       GUI's MarkerManager on the /marker service. Grey = no force; yellow ->
//       red as |F| goes from 0 to full_scale (default: the max_force cap, else
//       1000 N). For a joint spring the drawing is cosmetic: its force comes
//       from the joint angles, not from the drawn length.
//   <publish_rate>200</publish_rate> Hz of sim time. Publishes gz.msgs.Double on
//       /fastrunner/springs/<name>/force (N), /stretch (m) and /active (0 or 1)
//       for the GUI's Plotting plugin.

#include <gz/common/Console.hh>
#include <gz/math/Color.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/Utility.hh>
#include <gz/msgs/contacts.pb.h>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/marker.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport/Node.hh>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

namespace fastrunner
{
class FastRunnerSprings : public gz::sim::System,
                          public gz::sim::ISystemConfigure,
                          public gz::sim::ISystemPreUpdate
{
  struct JointState
  {
    std::string name;
    gz::sim::Joint joint{gz::sim::kNullEntity};
    double q{0}, dq{0}, tau{0};
    bool driven{false};  // a joint spring acts on it, so this plugin commands it
  };

  struct Term
  {
    std::size_t joint;  // index into joints
    double arm;         // m
    double offset;      // rad, joint angle at which this term's stretch is zero
  };

  struct Stage
  {
    double k;     // N/m
    double upTo;  // m, end of this stage (infinity for the last)
  };

  struct Spring
  {
    std::string name;
    std::vector<Term> terms;
    std::vector<Stage> stages;
    double damping{0};
    double maxForce{0};
    bool unilateral{false};
    std::vector<gz::sim::Entity> contactCollisions;
    double releaseDelay{0};
    double lastContact{-std::numeric_limits<double>::infinity()};
    // Two-point spring (instead of terms).
    bool attached{false};
    gz::sim::Link attachA{gz::sim::kNullEntity}, attachB{gz::sim::kNullEntity};
    gz::math::Vector3d pointA, pointB;
    double restLength{0};
    // Values from the latest step, for logging.
    bool on{false};
    double x{0}, xdot{0}, force{0};
    // Drawing (optional).
    bool draw{false};
    gz::sim::Entity drawLinkA{gz::sim::kNullEntity}, drawLinkB{gz::sim::kNullEntity};
    gz::math::Vector3d drawPointA, drawPointB;
    double drawRadius{0.006};
    double fullScale{1000.0};
    // Plot topics.
    gz::transport::Node::Publisher pubForce, pubStretch, pubActive;
  };

public:
  ~FastRunnerSprings() override
  {
    if (this->log.is_open())
      this->log.close();
  }

  void Configure(const gz::sim::Entity &_entity,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &_ecm,
                 gz::sim::EventManager &) override
  {
    this->model = gz::sim::Model(_entity);
    if (!this->model.Valid(_ecm))
    {
      gzerr << "[FastRunnerSprings] must be attached to a model.\n";
      return;
    }

    auto sdf = _sdf->Clone();
    this->printEvery = sdf->Get<int>("print_every", 0).first;

    for (auto s = sdf->FindElement("spring"); s; s = s->GetNextElement("spring"))
    {
      Spring spring;
      spring.name = s->Get<std::string>("name");

      for (auto j = s->FindElement("joint"); j; j = j->GetNextElement("joint"))
      {
        const auto jointName = j->Get<std::string>("name");
        const auto index = this->JointIndex(_ecm, jointName);
        if (index < 0)
          return;
        this->joints[index].driven = true;
        spring.terms.push_back({static_cast<std::size_t>(index),
                                j->Get<double>("arm"),
                                j->HasAttribute("offset") ? j->Get<double>("offset") : 0.0});
      }

      for (auto st = s->FindElement("stage"); st; st = st->GetNextElement("stage"))
      {
        spring.stages.push_back({st->Get<double>("k"),
            st->HasAttribute("up_to") ? st->Get<double>("up_to")
                                      : std::numeric_limits<double>::infinity()});
      }

      spring.damping = s->Get<double>("damping", 0.0).first;
      spring.maxForce = s->Get<double>("max_force", 0.0).first;
      spring.unilateral = s->Get<bool>("unilateral", false).first;
      spring.releaseDelay = s->Get<double>("release_delay", 0.0).first;

      for (auto c = s->FindElement("contact_link"); c;
           c = c->GetNextElement("contact_link"))
      {
        const auto linkName = c->Get<std::string>();
        gz::sim::Link link(this->model.LinkByName(_ecm, linkName));
        if (!link.Valid(_ecm))
        {
          gzerr << "[FastRunnerSprings] spring [" << spring.name
                << "]: contact link [" << linkName << "] not found.\n";
          return;
        }
        // The physics system fills in contacts for every collision that has
        // this component, so creating it is all that's needed.
        for (const auto col : link.Collisions(_ecm))
        {
          if (!_ecm.Component<gz::sim::components::ContactSensorData>(col))
            _ecm.CreateComponent(col, gz::sim::components::ContactSensorData());
          spring.contactCollisions.push_back(col);
        }
      }

      if (auto a = s->FindElement("attach"))
      {
        if (!this->ReadAttach(_ecm, s, a, spring))
          return;
      }

      if (auto d = s->FindElement("draw"))
      {
        if (!this->ReadDraw(_ecm, d, spring))
          return;
      }
      else if (spring.attached)
      {
        // A two-point spring is drawn where it really is.
        spring.draw = true;
        spring.drawLinkA = spring.attachA.Entity();
        spring.drawLinkB = spring.attachB.Entity();
        spring.drawPointA = spring.pointA;
        spring.drawPointB = spring.pointB;
      }
      spring.fullScale = spring.maxForce > 0.0 ? spring.maxForce : 1000.0;
      if (auto d = s->FindElement("draw"); d && d->HasAttribute("full_scale"))
        spring.fullScale = d->Get<double>("full_scale");

      if (spring.terms.empty() == !spring.attached || spring.stages.empty())
      {
        gzerr << "[FastRunnerSprings] spring [" << spring.name
              << "] needs either <joint>s or one <attach>, and at least one"
                 " <stage>.\n";
        return;
      }

      // gzmsg starts a new log line on every use, so build the line first.
      std::ostringstream msg;
      msg << "[FastRunnerSprings] " << spring.name << ":";
      for (const auto &t : spring.terms)
        msg << " " << this->joints[t.joint].name << " (arm " << t.arm
            << " m, offset " << t.offset << " rad)";
      if (spring.attached)
        msg << " " << spring.attachA.Name(_ecm).value_or("?") << " "
            << spring.pointA << " <-> " << spring.attachB.Name(_ecm).value_or("?")
            << " " << spring.pointB << " (rest length " << spring.restLength
            << " m)";
      msg << " | k:";
      for (const auto &st : spring.stages)
        msg << " " << st.k << " N/m to " << st.upTo << " m,";
      msg << " b " << spring.damping << " N*s/m, cap " << spring.maxForce
          << " N, " << (spring.unilateral ? "unilateral" : "bilateral")
          << ", " << spring.contactCollisions.size()
          << " contact collisions, release " << spring.releaseDelay << " s";
      if (spring.draw)
        msg << " | drawn " << spring.drawPointA << " -> " << spring.drawPointB;
      gzmsg << msg.str() << "\n";

      this->springs.push_back(std::move(spring));
    }

    // Log every joint of the model, not just the driven ones: two-point
    // springs depend on joints they don't command (the extensors on the hip).
    for (const auto jointEntity : this->model.Joints(_ecm))
    {
      gz::sim::Joint joint(jointEntity);
      if (const auto name = joint.Name(_ecm))
        this->JointIndex(_ecm, *name);
    }

    // Ask the physics system to report joint angles and velocities.
    for (auto &j : this->joints)
    {
      j.joint.EnablePositionCheck(_ecm, true);
      j.joint.EnableVelocityCheck(_ecm, true);
    }

    this->canonical = gz::sim::Link(this->model.CanonicalLink(_ecm));

    this->drawRate = sdf->Get<double>("draw_rate", 0.0).first;
    this->publishRate = sdf->Get<double>("publish_rate", 0.0).first;
    if (this->publishRate > 0.0)
    {
      for (auto &s : this->springs)
      {
        const std::string base = "/fastrunner/springs/" + s.name;
        s.pubForce = this->node.Advertise<gz::msgs::Double>(base + "/force");
        s.pubStretch = this->node.Advertise<gz::msgs::Double>(base + "/stretch");
        s.pubActive = this->node.Advertise<gz::msgs::Double>(base + "/active");
      }
      gzmsg << "[FastRunnerSprings] publishing /fastrunner/springs/<name>/"
               "{force,stretch,active} at " << this->publishRate << " Hz\n";
    }
    if (this->drawRate > 0.0)
      gzmsg << "[FastRunnerSprings] drawing springs at " << this->drawRate
            << " Hz on /marker\n";

    const auto logFile = sdf->Get<std::string>("log_file", "").first;
    if (!logFile.empty())
    {
      this->log.open(logFile);
      if (!this->log)
      {
        gzerr << "[FastRunnerSprings] can't open log file [" << logFile << "].\n";
      }
      else
      {
        this->log << "t,base_z";
        for (const auto &j : this->joints)
          this->log << ",q_" << j.name << ",dq_" << j.name << ",tau_" << j.name;
        for (const auto &s : this->springs)
          this->log << "," << s.name << "_on," << s.name << "_x," << s.name
                    << "_xdot," << s.name << "_F";
        this->log << "\n";
        gzmsg << "[FastRunnerSprings] logging to " << logFile << "\n";
      }
    }

    this->ready = true;
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info,
                 gz::sim::EntityComponentManager &_ecm) override
  {
    if (!this->ready || _info.paused)
      return;

    const double t = std::chrono::duration<double>(_info.simTime).count();

    // Joint states are empty until the physics system has run once.
    for (auto &j : this->joints)
    {
      const auto q = j.joint.Position(_ecm);
      const auto dq = j.joint.Velocity(_ecm);
      j.q = (q && !q->empty()) ? q->front() : 0.0;
      j.dq = (dq && !dq->empty()) ? dq->front() : 0.0;
      j.tau = 0.0;
    }

    for (auto &s : this->springs)
    {
      s.on = this->GateOn(_ecm, s, t);

      s.x = 0.0;
      s.xdot = 0.0;
      for (const auto &term : s.terms)
      {
        s.x += term.arm * (this->joints[term.joint].q - term.offset);
        s.xdot += term.arm * this->joints[term.joint].dq;
      }

      gz::math::Vector3d u;  // two-point spring: unit vector from a to b
      if (s.attached)
      {
        const auto pA = gz::sim::worldPose(s.attachA.Entity(), _ecm)
                            .CoordPositionAdd(s.pointA);
        const auto pB = gz::sim::worldPose(s.attachB.Entity(), _ecm)
                            .CoordPositionAdd(s.pointB);
        const double length = (pB - pA).Length();
        if (length > 1e-9)
          u = (pB - pA) / length;
        s.x = length - s.restLength;
        // Velocities are empty until the physics system has run once.
        const auto vA = s.attachA.WorldLinearVelocity(_ecm, s.pointA);
        const auto vB = s.attachB.WorldLinearVelocity(_ecm, s.pointB);
        if (vA && vB)
          s.xdot = (*vB - *vA).Dot(u);
      }

      s.force = 0.0;
      if (s.on && (!s.unilateral || s.x > 0.0))
      {
        s.force = Elastic(s.stages, s.x) + s.damping * s.xdot;
        // A cable or a push-only spring can't reverse its force, even when
        // the damping term would ask it to while the spring is unloading.
        if (s.unilateral)
          s.force = std::max(s.force, 0.0);
        if (s.maxForce > 0.0)
          s.force = std::clamp(s.force, -s.maxForce, s.maxForce);
      }

      for (const auto &term : s.terms)
        this->joints[term.joint].tau += -s.force * term.arm;

      if (s.attached && s.force != 0.0)
      {
        s.attachA.AddWorldWrench(_ecm, s.force * u, gz::math::Vector3d::Zero,
                                 s.pointA);
        s.attachB.AddWorldWrench(_ecm, -s.force * u, gz::math::Vector3d::Zero,
                                 s.pointB);
      }
    }

    // Only joints with a joint spring: the rest (the hips) are left to other
    // systems, such as a hip controller, whose commands this must not overwrite.
    for (auto &j : this->joints)
      if (j.driven)
        j.joint.SetForce(_ecm, {j.tau});

    if (this->log.is_open())
      this->WriteLog(_ecm, t);

    // Rates are in sim time, so a paused or slowed sim sends less.
    if (this->publishRate > 0.0 && t >= this->nextPublish)
    {
      this->nextPublish = t + 1.0 / this->publishRate;
      this->Publish();
    }
    if (this->drawRate > 0.0 && t >= this->nextDraw)
    {
      this->nextDraw = t + 1.0 / this->drawRate;
      this->Draw(_ecm);
    }

    if (this->printEvery > 0 && _info.iterations % this->printEvery == 0)
    {
      std::ostringstream msg;
      msg << "[FastRunnerSprings] t=" << t << " s";
      for (const auto &s : this->springs)
        msg << " | " << s.name << (s.on ? " on" : " off") << " x="
            << s.x * 1000.0 << " mm F=" << s.force << " N";
      gzmsg << msg.str() << "\n";
    }
  }

private:
  // Index of a joint in this->joints, adding it on first use. -1 if missing.
  int JointIndex(gz::sim::EntityComponentManager &_ecm, const std::string &_name)
  {
    for (std::size_t i = 0; i < this->joints.size(); ++i)
      if (this->joints[i].name == _name)
        return static_cast<int>(i);

    gz::sim::Joint joint(this->model.JointByName(_ecm, _name));
    if (!joint.Valid(_ecm))
    {
      gzerr << "[FastRunnerSprings] joint [" << _name << "] not found in model ["
            << this->model.Name(_ecm) << "].\n";
      return -1;
    }
    this->joints.push_back({_name, joint});
    return static_cast<int>(this->joints.size() - 1);
  }

  // Elastic force of a piecewise-linear spring. Each stage's stiffness applies
  // only to the part of the stretch inside that stage, so the force is
  // continuous at the breakpoints. Symmetric for x < 0.
  static double Elastic(const std::vector<Stage> &_stages, double _x)
  {
    const double ax = std::abs(_x);
    double force = 0.0, start = 0.0;
    for (const auto &st : _stages)
    {
      if (ax <= start)
        break;
      force += st.k * (std::min(ax, st.upTo) - start);
      start = st.upTo;
    }
    return std::copysign(force, _x);
  }

  // True while the spring may act. With no contact links it is always on.
  // Otherwise it is on while any listed collision touches something, and for
  // release_delay after the last contact so bouncing contacts don't chatter.
  bool GateOn(const gz::sim::EntityComponentManager &_ecm, Spring &_s, double _t)
  {
    if (_s.contactCollisions.empty())
      return true;

    for (const auto col : _s.contactCollisions)
    {
      const auto *contacts =
          _ecm.Component<gz::sim::components::ContactSensorData>(col);
      if (contacts && contacts->Data().contact_size() > 0)
      {
        _s.lastContact = _t;
        break;
      }
    }
    return (_t - _s.lastContact) <= _s.releaseDelay;
  }

  // Reads <attach link_a point_a link_b point_b/> and the rest length
  // (<rest_length>, or the start-pose length plus <slack>). False on a bad link.
  bool ReadAttach(gz::sim::EntityComponentManager &_ecm,
                  const sdf::ElementPtr &_spring, const sdf::ElementPtr &_a,
                  Spring &_s)
  {
    const auto nameA = _a->Get<std::string>("link_a");
    const auto nameB = _a->Get<std::string>("link_b");
    _s.attachA = gz::sim::Link(this->model.LinkByName(_ecm, nameA));
    _s.attachB = gz::sim::Link(this->model.LinkByName(_ecm, nameB));
    if (!_s.attachA.Valid(_ecm) || !_s.attachB.Valid(_ecm))
    {
      gzerr << "[FastRunnerSprings] spring [" << _s.name << "]: attach links ["
            << nameA << "] and/or [" << nameB << "] not found.\n";
      return false;
    }
    _s.pointA = _a->Get<gz::math::Vector3d>("point_a");
    _s.pointB = _a->Get<gz::math::Vector3d>("point_b");

    if (_spring->HasElement("rest_length"))
    {
      _s.restLength = _spring->Get<double>("rest_length");
    }
    else
    {
      // Poses here are the SDF start pose, composed down the link chain.
      const auto pA = gz::sim::worldPose(_s.attachA.Entity(), _ecm)
                          .CoordPositionAdd(_s.pointA);
      const auto pB = gz::sim::worldPose(_s.attachB.Entity(), _ecm)
                          .CoordPositionAdd(_s.pointB);
      _s.restLength = (pB - pA).Length() + _spring->Get<double>("slack", 0.0).first;
    }

    // Ask the physics system to report these links' world poses and velocities.
    for (auto *link : {&_s.attachA, &_s.attachB})
    {
      gz::sim::enableComponent<gz::sim::components::WorldPose>(_ecm, link->Entity());
      link->EnableVelocityChecks(_ecm, true);
    }
    _s.attached = true;
    return true;
  }

  // Reads <draw link_a point_a link_b point_b radius/>. False on a bad link.
  bool ReadDraw(gz::sim::EntityComponentManager &_ecm, const sdf::ElementPtr &_d,
                Spring &_s)
  {
    const auto nameA = _d->Get<std::string>("link_a");
    const auto nameB = _d->Get<std::string>("link_b");
    _s.drawLinkA = this->model.LinkByName(_ecm, nameA);
    _s.drawLinkB = this->model.LinkByName(_ecm, nameB);
    if (_s.drawLinkA == gz::sim::kNullEntity || _s.drawLinkB == gz::sim::kNullEntity)
    {
      gzerr << "[FastRunnerSprings] spring [" << _s.name << "]: draw links ["
            << nameA << "] and/or [" << nameB << "] not found.\n";
      return false;
    }
    _s.drawPointA = _d->Get<gz::math::Vector3d>("point_a");
    _s.drawPointB = _d->Get<gz::math::Vector3d>("point_b");
    if (_d->HasAttribute("radius"))
      _s.drawRadius = _d->Get<double>("radius");
    _s.draw = true;
    return true;
  }

  void Publish()
  {
    gz::msgs::Double msg;
    for (auto &s : this->springs)
    {
      msg.set_data(s.force);
      s.pubForce.Publish(msg);
      msg.set_data(s.x);
      s.pubStretch.Publish(msg);
      msg.set_data(s.on ? 1.0 : 0.0);
      s.pubActive.Publish(msg);
    }
  }

  // Sends one cylinder marker per drawn spring, in world coordinates.
  void Draw(const gz::sim::EntityComponentManager &_ecm)
  {
    for (std::size_t i = 0; i < this->springs.size(); ++i)
    {
      const auto &s = this->springs[i];
      if (!s.draw)
        continue;

      const auto pA = gz::sim::worldPose(s.drawLinkA, _ecm)
                          .CoordPositionAdd(s.drawPointA);
      const auto pB = gz::sim::worldPose(s.drawLinkB, _ecm)
                          .CoordPositionAdd(s.drawPointB);
      const gz::math::Vector3d axis = pB - pA;
      const double length = axis.Length();
      if (length < 1e-6)
        continue;

      // A unit cylinder lies along its z axis; turn z onto the spring.
      gz::math::Quaterniond rot;
      rot.SetFrom2Axes(gz::math::Vector3d::UnitZ, axis / length);

      gz::math::Color color(0.55, 0.55, 0.55, 1.0);
      if (std::abs(s.force) > 1e-6)
      {
        const double f = std::clamp(std::abs(s.force) / s.fullScale, 0.0, 1.0);
        color = gz::math::Color(1.0, 0.85 * (1.0 - f), 0.0, 1.0);
      }

      gz::msgs::Marker marker;
      marker.set_ns("fastrunner_springs");
      marker.set_id(i + 1);
      marker.set_action(gz::msgs::Marker::ADD_MODIFY);
      marker.set_type(gz::msgs::Marker::CYLINDER);
      marker.set_visibility(gz::msgs::Marker::GUI);
      gz::msgs::Set(marker.mutable_pose(),
                    gz::math::Pose3d((pA + pB) / 2.0, rot));
      gz::msgs::Set(marker.mutable_scale(),
                    gz::math::Vector3d(2 * s.drawRadius, 2 * s.drawRadius, length));
      gz::msgs::Set(marker.mutable_material()->mutable_ambient(), color);
      gz::msgs::Set(marker.mutable_material()->mutable_diffuse(), color);
      gz::msgs::Set(marker.mutable_material()->mutable_emissive(), color * 0.5);
      // Expire after a few missed refreshes, so a spring that stops being
      // drawn (or a sim that ends) doesn't leave a stale cylinder behind.
      const double life = std::max(0.2, 3.0 / this->drawRate);
      marker.mutable_lifetime()->set_sec(static_cast<int64_t>(life));
      marker.mutable_lifetime()->set_nsec(
          static_cast<int32_t>((life - std::floor(life)) * 1e9));
      // One-way request: no reply, so the physics step never waits on the GUI.
      this->node.Request("/marker", marker);
    }
  }

  void WriteLog(const gz::sim::EntityComponentManager &_ecm, double _t)
  {
    // Compose the pose chain: the WorldPose component isn't filled by default.
    const auto pose = gz::sim::worldPose(this->canonical.Entity(), _ecm);
    this->log << _t << "," << pose.Pos().Z();
    for (const auto &j : this->joints)
      this->log << "," << j.q << "," << j.dq << "," << j.tau;
    for (const auto &s : this->springs)
      this->log << "," << (s.on ? 1 : 0) << "," << s.x << "," << s.xdot << ","
                << s.force;
    this->log << "\n";
  }

  gz::sim::Model model{gz::sim::kNullEntity};
  gz::sim::Link canonical{gz::sim::kNullEntity};
  std::vector<JointState> joints;
  std::vector<Spring> springs;
  std::ofstream log;
  int printEvery{0};
  bool ready{false};
  gz::transport::Node node;
  double drawRate{0}, publishRate{0};
  double nextDraw{0}, nextPublish{0};
};
}  // namespace fastrunner

GZ_ADD_PLUGIN(fastrunner::FastRunnerSprings, gz::sim::System,
              fastrunner::FastRunnerSprings::ISystemConfigure,
              fastrunner::FastRunnerSprings::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(fastrunner::FastRunnerSprings, "fastrunner::FastRunnerSprings")
