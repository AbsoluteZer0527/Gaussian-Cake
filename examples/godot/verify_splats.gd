extends SceneTree
## godot --headless --path examples/godot --script res://verify_splats.gd -- --cache=/path/to/clip.gcsplat
const Cache = preload("res://splat_cache.gd")
var failures := 0

func check(ok: bool, message: String) -> void:
	if not ok:
		failures += 1
		printerr("FAIL: " + message)

func _initialize() -> void:
	var path := "res://morph.gcsplat"
	for argument in OS.get_cmdline_user_args():
		if argument.begins_with("--cache="):
			path = argument.trim_prefix("--cache=")
	var cache := Cache.new()
	check(cache.load_file(path), cache.error)
	if not cache.error.is_empty():
		quit(1)
		return
	var original: PackedByteArray = cache.data
	check(cache.interval(0) == 0, "first interval")
	check(cache.interval(cache.duration) == cache.frames-2, "last interval")
	check(cache.frame_image(0).get_width() == Cache.TEXTURE_WIDTH, "frame texture layout")
	var moved := false
	for i in range(cache.count):
		var start: Vector3 = cache.position_at(0, i)
		var end: Vector3 = cache.position_at(cache.frames-1, i)
		check(cache.bounds.has_point(start) and cache.bounds.has_point(end), "endpoint bounds")
		moved = moved or start.distance_to(end) > 0.0001
	check(moved, "fixture contains animated motion")
	var bad := original.duplicate()
	bad[0] = 0
	check(not cache.load_bytes(bad), "reject wrong magic")
	bad = original.duplicate()
	bad.encode_u32(8, 999)
	check(not cache.load_bytes(bad), "reject future version")
	check(not cache.load_bytes(original.slice(0, original.size()-1)), "reject truncation")
	bad = original.duplicate()
	bad.encode_u32(16, 0xffffffff)
	check(not cache.load_bytes(bad), "reject oversized dimensions before allocation")
	bad = original.duplicate()
	bad.encode_float(68, 0)
	check(not cache.load_bytes(bad), "reject unordered times")
	var payload: int = 64+4*original.decode_u32(20)
	bad = original.duplicate()
	bad.encode_float(payload, NAN)
	check(not cache.load_bytes(bad), "reject NaN")
	bad = original.duplicate()
	for i in range(4):
		bad.encode_float(payload+12+4*i, 0)
	check(not cache.load_bytes(bad), "reject zero quaternion")
	bad = original.duplicate()
	bad.encode_float(payload+52, 2)
	check(not cache.load_bytes(bad), "reject invalid opacity")
	check(cache.load_bytes(original), "reload after rejected file")
	print("Godot splat reader: %d failures; %d splats, %d frames" % [failures, cache.count, cache.frames])
	quit(0 if failures == 0 else 1)
