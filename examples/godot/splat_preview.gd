extends Node3D

@onready var splats = %Splats
@onready var timeline: HSlider = %Timeline
@onready var status: Label = %Status
@onready var camera_rig: Node3D = %CameraRig
@onready var camera: Camera3D = %Camera
var updating := false

func _ready() -> void:
	if not splats.error.is_empty():
		status.text = splats.error
		return
	timeline.max_value = splats.cache.duration
	timeline.editable = true
	status.text = "%s splats · %s frames · %.2f seconds" % [splats.cache.count, splats.cache.frames, splats.cache.duration]
	for argument in OS.get_cmdline_user_args():
		if argument.begins_with("--capture="):
			_capture(argument.trim_prefix("--capture="))

func _capture(path: String) -> void:
	splats.playing = false
	var sample := 0.5
	for argument in OS.get_cmdline_user_args():
		if argument.begins_with("--sample="):
			sample = argument.trim_prefix("--sample=").to_float()
		if argument == "--orthographic":
			camera.projection = Camera3D.PROJECTION_ORTHOGONAL
		if argument == "--transformed":
			splats.rotation.y = 0.6
			splats.scale = Vector3(0.8, 1.1, 0.7)
	splats.seek(splats.cache.duration * clampf(sample, 0.0, 1.0))
	# Let the textures, instance buffer and shader reach the rendering thread.
	await get_tree().process_frame
	await RenderingServer.frame_post_draw
	var result := get_viewport().get_texture().get_image().save_png(path)
	get_tree().quit(0 if result == OK else 1)

func _scrub(value: float) -> void:
	if not updating and splats.error.is_empty():
		splats.playing = false
		splats.seek(value)

func _process(delta: float) -> void:
	camera_rig.rotate_y((float(Input.is_key_pressed(KEY_RIGHT)) - float(Input.is_key_pressed(KEY_LEFT))) * delta)
	if splats.error.is_empty():
		updating = true
		timeline.value = splats.time
		updating = false

func _unhandled_key_input(event: InputEvent) -> void:
	if event is InputEventKey and event.pressed and not event.echo:
		if event.keycode == KEY_SPACE:
			splats.playing = not splats.playing
		elif event.keycode == KEY_O:
			camera.projection = Camera3D.PROJECTION_ORTHOGONAL if camera.projection == Camera3D.PROJECTION_PERSPECTIVE else Camera3D.PROJECTION_PERSPECTIVE
