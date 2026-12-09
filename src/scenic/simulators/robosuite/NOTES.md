# Interface between Robosuite and Scenic
# design choices
- Targets robosuite's built-in robots, grippers and objects on their default controller configs, custom robots may or may not break.
- The GR1 humanoids and their Fourier hands aren't supported. Require completely different math to make work.
- `SpotWithArm` isn't supported because it kept falling over; `SpotWithArmFloating` is.
- The Inspire hands are supported only on their own robots, `PandaDexRH` and `PandaDexLH`. They do not fit right on other wrists.
- A scene needs exactly one unrotated Table and at least one Robot.
- Each simulation compiles a fresh MuJoCo model from its scene. This choice was assuming objects needed their physical properties like size to be mutated, not just position. Without this assumption, optimizations can be reset by not recompiling the models each time (est gains VERY roughly around 25% for default environment duration of 300)
- A Robot's shape is its exact collision geometry in robosuite's start pose, shrunk 1 mm and cached in `~/.cache/scenic/robosuite`.
- Uncommanded arms tend to sag (robosuite is built on the assumption everything is constantly commanded). `HoldPosition` holds it in place.
- Torsos and heads use absolute input and hold their start pose, because arms sometimes pull them off balance and mess things up.
- Grippers hold their last command; the Inspire hands only fully open or close.
- Joint state isn't an easily accessible Scenic property; `PrintJoints` prints it.
