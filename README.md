# libbullet

Bullet Physics 3.25 for Echo. The C++ library is vendored under `third_party/bullet3` and compiled in by `module.eco`; there is nothing to install. Echo talks to a small `extern "C"` shim (`c/bt.h`), never to Bullet's classes, and `src/` wraps that shim in `namespace bt`.

```echo
bt::World $world = bt::World();
bt::Body $ground = bt::Body(bt::Shape(plane: bt::Vec3(0.0f, 1.0f, 0.0f)));
bt::Body $ball = bt::Body(bt::Shape(sphere: 0.5f), 1.0f, at: bt::Transform(bt::Vec3(0.0f, 5.0f, 0.0f)));
guard $world->add($ground) else ($e) { die("{$e}"); }
guard $world->add($ball) else ($e) { die("{$e}"); }

for (int32 $i = 0; $i < 120; $i++) {
    $world->step(1.0f / 60.0f);
}
echo $ball->position()->y;   // resting at 0.5
```

## Ownership

A `World` holds everything added to it, a `Body` its `Shape`, a compound its children, a joint its bodies, a vehicle its chassis, a soft body the bodies it is anchored to. Nothing Bullet still points at can be freed. Failures come back as `result<T, bt::Error>` / `status<bt::Error>`.

## For an engine with its own loop

The plain API steps with Bullet's accumulator and interpolates into each body's motion state. An engine that runs its own fixed passes and interpolates on its own side wants the other half:

- `World::advance(dt)`: exactly one step, no accumulator, no interpolation.
- `Body::setSlot(int32)` and `World::moving(array<BodyPose>&)`: every awake dynamic body's slot and transform in one call, so a step's sync costs what moved, not what exists.
- `Shape::heightfield(borrowing: HeightSamples)`: a heightfield over heights you already hold, read in place. Nothing is copied or scanned; a write into your array is seen by the next query. `accelerate:` builds Bullet's chunked min/max tree once for fast long rays.
- `World::reserve(bodies:)`, `World::refresh(Body)` (with `setUpdateAllAabbs(false)`, a moved static refreshes only its own box), and fill-into variants of `events`, `overlap`, `rays` and `debugLines` that reuse the caller's buffer.
- Two static bodies never pair, and with `setUpdateAllAabbs(false)` a step of a parallel world (`World(threads:)`) walks only what can move: 33 000 sleeping statics cost it 0.04 ms, against 1 ms for Bullet's own loops.
- `sweep(..., facing: true)` counts only surfaces the shape moves into, so a shape that starts inside something can move out: what collide and slide needs.
- `Body::setDebugDraw(false)` keeps a huge body (a terrain) out of the debug lines.

visu builds its `visu::physics` module on exactly these.

## Commands

```bash
echoc test
echoc run -m examples --target drop
echoc run -m examples --target character
```

Examples: `drop`, `pendulum`, `ragdoll`, `triggers`, `vehicle`, `character`, `cloth`.
