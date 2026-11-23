# Run after --headless --editor --import with:
# godot --headless --path examples/godot --script res://verify_import.gd
extends SceneTree

func _initialize() -> void:
	var packed := load("res://morph.glb") as PackedScene
	if not packed:
		fail("GLB did not import as a PackedScene")
		return
	var scene := packed.instantiate()
	root.add_child(scene)
	var players := scene.find_children("*", "AnimationPlayer", true, false)
	var meshes := scene.find_children("*", "MeshInstance3D", true, false)
	if players.is_empty() or meshes.is_empty():
		fail("Missing AnimationPlayer or mesh")
		return
	var player: AnimationPlayer = players[0]
	var mesh: MeshInstance3D = meshes[0]
	var animation_name: StringName
	for name in player.get_animation_list():
		if name != "RESET":
			animation_name = name
			break
	if animation_name.is_empty() or mesh.get_blend_shape_count() == 0:
		fail("Missing morph animation or blend shapes")
		return
	player.play(animation_name)
	player.advance(0)
	var animation := player.get_animation(animation_name)
	for fraction in [0.0, 0.5, 1.0]:
		player.seek(animation.length * fraction, true)
		var total := 0.0
		for i in mesh.get_blend_shape_count():
			total += mesh.get_blend_shape_value(i)
		if (fraction == 0.0 and abs(total) > 0.001) or (fraction > 0.0 and total < 0.9):
			fail("Blend shape tracks did not evaluate at " + str(fraction))
			return
	print("PASS Godot GLB import/playback: ", mesh.get_blend_shape_count(), " blend shapes, ", animation.length, " seconds")
	quit(0)

func fail(message: String) -> void:
	push_error(message)
	quit(1)
