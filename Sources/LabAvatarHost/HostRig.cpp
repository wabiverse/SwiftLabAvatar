#include "LabAvatarHost/HostRig.h"

#include "KawaiiPhysics/Integration/Evaluation.h"
#include "KawaiiPhysics/Integration/Pose.h"
#include "KawaiiPhysics/Integration/Skeleton.h"
#include "KawaiiPhysics/Library/AnimNode_KawaiiPhysics.h"

namespace KawaiiPhysics {

namespace {

Transform read(const double *v)
{
    Transform t;
    t.translation = Vec3(v[0], v[1], v[2]);
    t.rotation = Quat(v[3], v[4], v[5], v[6]);
    return t;
}

void write(const Transform &t, double *v)
{
    v[0] = t.translation.x;
    v[1] = t.translation.y;
    v[2] = t.translation.z;
    v[3] = t.rotation.x;
    v[4] = t.rotation.y;
    v[5] = t.rotation.z;
    v[6] = t.rotation.w;
}

/// the host's bones as the solver reads them
class Bones final : public SkeletonView {
public:
    std::vector<std::string> names;
    std::vector<BoneIndex> parents;
    std::vector<Transform> rest;

    int boneCount() const override { return static_cast<int>(names.size()); }
    std::string_view boneName(BoneIndex bone) const override { return names[bone]; }
    BoneIndex parent(BoneIndex bone) const override { return parents[bone]; }
    Transform refPoseLocal(BoneIndex bone) const override { return rest[bone]; }
    BoneIndex findBone(std::string_view name) const override
    {
        for (size_t i = 0; i < names.size(); ++i) {
            if (names[i] == name) return static_cast<BoneIndex>(i);
        }
        return kInvalidBone;
    }
};

/// the animated pose, kept in local space and turned into component space only when read
class LocalPose final : public PoseBuffer {
public:
    const Bones *bones = nullptr;
    std::vector<Transform> local;
    mutable std::vector<Transform> component;
    mutable bool stale = true;

    Transform getLocalSpace(BoneIndex bone) const override { return local[bone]; }
    void setLocalSpace(BoneIndex bone, const Transform &transform) override
    {
        local[bone] = transform;
        stale = true;
    }
    Transform getComponentSpace(BoneIndex bone) const override
    {
        settle();
        return component[bone];
    }
    void setComponentSpace(BoneIndex bone, const Transform &transform) override
    {
        settle();
        const BoneIndex p = bones->parents[bone];
        local[bone] = p < 0 ? transform : component[p].inverse() * transform;
        stale = true;
    }

private:
    // parents always come before their children
    void settle() const
    {
        if (!stale) return;
        component.resize(local.size());
        for (size_t i = 0; i < local.size(); ++i) {
            const BoneIndex p = bones->parents[i];
            component[i] = p < 0 ? local[i] : component[p] * local[i];
        }
        stale = false;
    }
};

} // namespace

struct HostRig::State {
    Bones bones;
    LocalPose pose;
    SimulationSettings settings;
    Services services;
    Vec3 gravity{0.0, -9.8, 0.0};
    std::vector<std::unique_ptr<PhysicsNode>> chains;
    std::vector<BoneTransform> swung;
    Transform last;
    bool placed = false;
    uint64_t frame = 0;
    double time = 0.0;
};

HostRig::HostRig() : state(std::make_unique<State>()) {}

HostRig::~HostRig() = default;

HostRig *HostRig::create(const std::vector<std::string> &names,
                         const std::vector<int> &parents,
                         const std::vector<double> &rest)
{
    auto *rig = new HostRig();
    State &s = *rig->state;
    for (size_t i = 0; i < names.size(); ++i) {
        s.bones.names.push_back(names[i]);
        s.bones.parents.push_back(parents[i]);
        s.bones.rest.push_back(read(rest.data() + i * 7));
    }
    s.pose.bones = &s.bones;
    s.pose.local = s.bones.rest;
    s.settings.useFixedSubstepping = true;
    s.services.settings = &s.settings;
    return rig;
}

void HostRig::destroy(HostRig *rig) { delete rig; }

void HostRig::setGravity(double x, double y, double z)
{
    state->gravity = Vec3(x, y, z);
    state->settings.worldGravity = state->gravity;
}

int HostRig::addChain(const std::string &root,
                      double damping,
                      double stiffness,
                      double radius,
                      double limitAngle,
                      double worldDampingLocation,
                      double worldDampingRotation)
{
    auto node = std::make_unique<PhysicsNode>();
    node->rootBone.name = root;
    node->gravity = state->gravity;
    node->physicsSettings.damping = static_cast<float>(damping);
    node->physicsSettings.stiffness = static_cast<float>(stiffness);
    node->physicsSettings.radius = static_cast<float>(radius);
    node->physicsSettings.limitAngle = static_cast<float>(limitAngle);
    node->physicsSettings.worldDampingLocation = static_cast<float>(worldDampingLocation);
    node->physicsSettings.worldDampingRotation = static_cast<float>(worldDampingRotation);
    // the host works in meters, where the solver's own teleport distance means three hundred
    node->teleportDistanceThreshold = 3.0f;
    state->chains.push_back(std::move(node));
    return static_cast<int>(state->chains.size()) - 1;
}

void HostRig::addRoot(int chain, const std::string &root)
{
    if (chain < 0 || chain >= static_cast<int>(state->chains.size())) return;
    RootBoneSetting setting;
    setting.rootBone.name = root;
    state->chains[chain]->additionalRootBones.push_back(setting);
}

void HostRig::addConstraint(int chain, const std::string &first, const std::string &second)
{
    if (chain < 0 || chain >= static_cast<int>(state->chains.size())) return;
    ModifyBoneConstraint constraint;
    constraint.bone1.name = first;
    constraint.bone2.name = second;
    state->chains[chain]->boneConstraints.push_back(constraint);
}

void HostRig::addSphere(int chain, const std::string &bone, double x, double y, double z, double radius)
{
    if (chain < 0 || chain >= static_cast<int>(state->chains.size())) return;
    SphericalLimit limit;
    limit.drivingBone.name = bone;
    limit.offsetLocation = Vec3(x, y, z);
    limit.radius = static_cast<float>(radius);
    state->chains[chain]->sphericalLimits.push_back(limit);
}

void HostRig::addCapsule(int chain,
                         const std::string &bone,
                         double x,
                         double y,
                         double z,
                         double qx,
                         double qy,
                         double qz,
                         double qw,
                         double radius,
                         double length)
{
    if (chain < 0 || chain >= static_cast<int>(state->chains.size())) return;
    CapsuleLimit limit;
    limit.drivingBone.name = bone;
    limit.offsetLocation = Vec3(x, y, z);
    limit.offsetRotation = Quat(qx, qy, qz, qw);
    limit.radius = static_cast<float>(radius);
    limit.length = static_cast<float>(length);
    state->chains[chain]->capsuleLimits.push_back(limit);
}

int HostRig::initialize()
{
    int ready = 0;
    for (auto &chain : state->chains) {
        if (chain->initialize(state->bones, state->services)) ++ready;
    }
    return ready;
}

void HostRig::reset()
{
    for (auto &chain : state->chains) {
        chain->resetDynamics();
    }
    state->placed = false;
}

int HostRig::boneCount() const { return state->bones.boneCount(); }

void HostRig::step(double dt, double *pose, const double *world)
{
    State &s = *state;
    const int count = s.bones.boneCount();
    for (int i = 0; i < count; ++i) {
        s.pose.local[i] = read(pose + i * 7);
    }
    s.pose.stale = true;

    const Transform now = read(world);
    ComponentMotion motion;
    motion.componentToWorld = now;
    if (s.placed) {
        motion.moveTranslation = now.translation - s.last.translation;
        motion.moveRotation = now.rotation * s.last.rotation.inverse();
    } else {
        motion.isTeleport = true;
    }
    s.last = now;
    s.placed = true;

    s.time += dt;
    ++s.frame;
    FrameTime time;
    time.deltaTime = dt;
    time.timeSeconds = s.time;
    time.frameIndex = s.frame;

    PreUpdateContext before;
    before.skeleton = &s.bones;
    before.time = time;
    before.motion = motion;
    before.services = &s.services;

    EvaluationContext context;
    context.skeleton = &s.bones;
    context.pose = &s.pose;
    context.time = time;
    context.motion = motion;
    context.services = &s.services;

    for (auto &chain : s.chains) {
        chain->preUpdate(before);
        s.swung.clear();
        if (!chain->evaluate(context, s.swung)) continue;
        for (const BoneTransform &bone : s.swung) {
            s.pose.setComponentSpace(bone.bone, bone.transform);
        }
    }

    for (int i = 0; i < count; ++i) {
        write(s.pose.local[i], pose + i * 7);
    }
}

} // namespace KawaiiPhysics
