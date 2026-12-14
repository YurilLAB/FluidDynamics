// The smallest useful character: one walk clip, foot placement over stairs. Mirrors the
// README snippet and runs as a CTest case so the documentation cannot drift from the API.
#include <cstdio>
#include <vector>

#include "fd/anim/layer_stack.hpp"
#include "fd/io/test_rigs.hpp"
#include "fd/procedural/foot_placement.hpp"

int main() {
  const auto ground = fd::proc::HeightfieldGround::stairs(0.15f, 0.3f, 4);

  // Shared, read-only data.
  fd::Skeleton skeleton = fd::rigs::humanoid();
  fd::anim::AnimationClip walk = fd::rigs::locomotion_clip(skeleton, fd::rigs::walk_params());

  // Per-character state.
  fd::anim::ClipPlayer player(&walk);
  fd::anim::LayerStack layers(skeleton);
  layers.add_layer({"base", &player, fd::anim::LayerMode::Override, {}, 1.0f, {}});

  auto b = [&](const char* n) { return skeleton.find(n); };
  fd::proc::FootPlacement feet(b("pelvis"), {{b("thigh_l"), b("calf_l"), b("foot_l")}, {b("thigh_r"), b("calf_r"), b("foot_r")}},
                               &ground);
  fd::ModifierPipeline pipeline;
  pipeline.add(&feet);

  // Every frame: walk up the stairs.
  std::vector<fd::Transform> local(skeleton.bone_count()), model(skeleton.bone_count());
  const float dt = 1.0f / 60.0f;
  for (int frame = 0; frame < 240; ++frame) {
    fd::Transform world = fd::Transform::from_translation({0.0f, 0.0f, -0.5f + 1.2f * static_cast<float>(frame) * dt});
    world.translation.y = ground.height(world.translation.x, world.translation.z);
    layers.advance(dt);
    layers.evaluate(local);
    fd::local_to_model(skeleton, local, model);
    fd::PoseContext ctx{&skeleton, local, model, world, dt};
    pipeline.run(ctx);  // model now holds the adapted pose
  }
  const fd::Status ok = fd::validate_pose(skeleton, local);
  std::printf("final pose %s, pelvis offset %.3f m\n", ok.is_ok() ? "valid" : ok.to_string().c_str(),
              static_cast<double>(feet.pelvis_offset()));
  return ok.is_ok() ? 0 : 1;
}
