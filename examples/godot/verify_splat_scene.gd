extends SceneTree
## Verify the editable example and player controls without a GPU.
var failures := 0

func check(ok: bool, label: String) -> void:
	if not ok:
		failures += 1
		printerr("FAIL: " + label)

func _initialize() -> void:
	_run.call_deferred()

func _run() -> void:
	var scene := load("res://splats.tscn") as PackedScene
	check(scene != null, "editable scene loads")
	if scene == null:
		quit(1)
		return
	var instance := scene.instantiate()
	var player = instance.get_node("Splats")
	for argument in OS.get_cmdline_user_args():
		if argument.begins_with("--cache="):
			player.cache_path = argument.trim_prefix("--cache=")
	root.add_child(instance)
	check(player.error.is_empty(), "cache loads: " + player.error)
	if not player.error.is_empty():
		quit(1)
		return
	player.playing = false
	player.seek(player.cache.duration)
	check(player.time == player.cache.duration, "seek reaches exact last sample")
	check(player.loaded_frame == player.cache.frames-2, "last interpolation interval")
	player.seek(0)
	check(player.time == 0 and player.loaded_frame == 0, "seek reaches exact start")
	player.playing = true
	player._process(0.1)
	check(player.time > 0, "play advances")
	player.playing = false
	var paused: float = player.time
	player._process(0.1)
	check(player.time == paused, "pause holds")
	player.seek(player.cache.duration)
	player.playing = true
	player._process(0.1)
	check(player.time < player.cache.duration, "ping pong reverses at end")
	player.ping_pong = false
	player.seek(player.cache.duration)
	player._process(0.1)
	check(is_equal_approx(player.time, 0.1), "loop wraps")
	check(player.multimesh.instance_count == player.cache.count, "one instance per splat")
	var sorted := true
	for i in range(1, player.order.size()):
		sorted = sorted and player.depths[player.order[i-1]] <= player.depths[player.order[i]]
	check(sorted, "back-to-front sorting")
	print("Godot splat scene: %d failures" % failures)
	instance.queue_free()
	quit(0 if failures == 0 else 1)
