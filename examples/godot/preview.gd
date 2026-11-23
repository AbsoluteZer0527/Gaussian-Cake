extends Node3D

@export_range(0.0, 5.0, 0.1) var orbit_speed := 1.0

@onready var camera_rig: Node3D = %CameraRig
@onready var model: Node3D = %Morph
@onready var slider: HSlider = %Timeline
@onready var status: Label = %Status

var player: AnimationPlayer
var animation_name: StringName
var updating_slider := false
var playing := true

func _ready() -> void:
	for node in model.find_children("*", "AnimationPlayer", true, false):
		player = node
		break
	if not player:
		_show_error("No AnimationPlayer found in the imported scene.")
		return
	for name in player.get_animation_list():
		if name != "RESET":
			animation_name = name
			break
	if animation_name.is_empty():
		_show_error("No morph animation found.")
		return
	var animation := player.get_animation(animation_name)
	animation.loop_mode = Animation.LOOP_PINGPONG
	slider.max_value = animation.length
	slider.editable = true
	player.play(animation_name)
	for argument in OS.get_cmdline_user_args():
		if argument.begins_with("--capture="):
			_capture(argument.trim_prefix("--capture="))

func _show_error(message: String) -> void:
	playing = false
	status.text = message
	status.show()

func _capture(path: String) -> void:
	playing = false
	player.pause()
	player.seek(player.get_animation(animation_name).length * 0.5, true)
	updating_slider = true
	slider.value = player.current_animation_position
	updating_slider = false
	await RenderingServer.frame_post_draw
	var result := get_viewport().get_texture().get_image().save_png(path)
	get_tree().quit(0 if result == OK else 1)

func _scrub(value: float) -> void:
	if player and not animation_name.is_empty() and not updating_slider:
		playing = false
		player.pause()
		player.seek(value, true)

func _process(delta: float) -> void:
	var direction := float(Input.is_key_pressed(KEY_RIGHT)) - float(Input.is_key_pressed(KEY_LEFT))
	camera_rig.rotate_y(direction * orbit_speed * delta)
	if player and playing:
		updating_slider = true
		slider.value = player.current_animation_position
		updating_slider = false

func _unhandled_key_input(event: InputEvent) -> void:
	if event is InputEventKey and event.pressed and not event.echo and event.keycode == KEY_SPACE and player and not animation_name.is_empty():
		playing = not playing
		if playing:
			player.play(animation_name)
		else:
			player.pause()
