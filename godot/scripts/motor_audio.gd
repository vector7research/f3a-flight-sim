## Procedural electric-drive sound
class_name MotorAudio
extends AudioStreamPlayer3D

const MIX_RATE := 22050.0
var rpm := 0.0
var load := 0.0       # 0..1, from throttle
var contra := true    # two propellers, or one that turns faster
var top_rpm := 4500.0
var _phase := 0.0
var _phase2 := 0.0
var _noise_lp := 0.0
var _playback: AudioStreamGeneratorPlayback
var _rng := RandomNumberGenerator.new()


func _ready() -> void:
	var gen := AudioStreamGenerator.new()
	gen.mix_rate = MIX_RATE
	gen.buffer_length = 0.1
	stream = gen
	unit_size = 12.0
	max_db = 6.0
	doppler_tracking = AudioStreamPlayer3D.DOPPLER_TRACKING_IDLE_STEP
	attenuation_model = AudioStreamPlayer3D.ATTENUATION_INVERSE_DISTANCE
	play()
	_playback = get_stream_playback()


func _process(_delta: float) -> void:
	if _playback == null:
		return
	var frames := _playback.get_frames_available()
	var f1 := maxf(rpm, 1.0) / 60.0 * 2.0
	var f2 := f1 * 1.013
	var amp := clampf(rpm / top_rpm, 0.0, 1.0)
	var vol := (0.15 + 0.85 * load) * amp
	for i in frames:
		_phase = fmod(_phase + f1 / MIX_RATE, 1.0)
		_phase2 = fmod(_phase2 + f2 / MIX_RATE, 1.0)
		var tone := sin(TAU * _phase) * 0.5 + sin(TAU * _phase * 2.0) * 0.25 + (sin(TAU * _phase2) * 0.35 if contra else 0.0)
		tone += sin(TAU * _phase * 14.0) * 0.06 * load
		_noise_lp = lerpf(_noise_lp, _rng.randf_range(-1.0, 1.0), 0.25)
		var s := (tone * 0.6 + _noise_lp * 0.5) * vol * 0.5
		_playback.push_frame(Vector2(s, s))
