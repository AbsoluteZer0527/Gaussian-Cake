extends MultiMeshInstance3D
## Proof-of-integration player: GPU interpolation/projection, CPU depth sort.
## One cloud, one active camera. Intended for modest desktop examples, not large captures.

const Cache = preload("res://splat_cache.gd")
@export_file("*.gcsplat") var cache_path := "res://morph.gcsplat"
@export var playing := true
@export var ping_pong := true
@export_range(0.0, 4.0, 0.05) var speed := 1.0
@export var time := 0.0
var error := ""
var cache: RefCounted
var phase := 0.0
var shader_material: ShaderMaterial
var frame_a: ImageTexture
var frame_b: ImageTexture
var loaded_frame := -1
var order: Array[int] = []
var depths := PackedFloat32Array()
var instance_buffer := PackedFloat32Array()

func _ready() -> void:
	cache = Cache.new()
	if not cache.load_file(cache_path):
		error = cache.error
		return
	if cache.count > 50000:
		error = "This CPU-sorted example supports up to 50,000 splats. Start with 5,000."
		return
	shader_material = ShaderMaterial.new()
	shader_material.shader = preload("res://splat.gdshader")
	material_override = shader_material
	cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	multimesh = MultiMesh.new()
	multimesh.transform_format = MultiMesh.TRANSFORM_3D
	multimesh.use_custom_data = true
	var quad := QuadMesh.new()
	quad.size = Vector2(2.0, 2.0)
	multimesh.mesh = quad
	multimesh.instance_count = cache.count
	multimesh.custom_aabb = cache.bounds.grow(0.05)
	order.resize(cache.count)
	depths.resize(cache.count)
	instance_buffer.resize(cache.count * 16)
	for i in range(cache.count):
		order[i] = i
		# Row-major 3x4 identity + four custom floats.
		instance_buffer[i*16] = 1.0
		instance_buffer[i*16+5] = 1.0
		instance_buffer[i*16+10] = 1.0
	seek(time)

func seek(seconds: float) -> void:
	if cache == null or not error.is_empty():
		return
	time = clampf(seconds, 0.0, cache.duration)
	phase = time
	_update_frame()

func _process(delta: float) -> void:
	if cache == null or not error.is_empty():
		return
	if playing:
		phase += delta * speed
		time = pingpong(phase, cache.duration) if ping_pong else fposmod(phase, cache.duration)
	_update_frame() # Re-sort even when paused: camera and node transforms may move.

func _update_frame() -> void:
	var camera := get_viewport().get_camera_3d()
	if camera == null:
		return
	var a: int = cache.interval(time)
	if loaded_frame != a:
		if frame_a == null:
			frame_a = ImageTexture.create_from_image(cache.frame_image(a))
			frame_b = ImageTexture.create_from_image(cache.frame_image(a+1))
		else:
			frame_a.update(cache.frame_image(a))
			frame_b.update(cache.frame_image(a+1))
		shader_material.set_shader_parameter("frame_a", frame_a)
		shader_material.set_shader_parameter("frame_b", frame_b)
		loaded_frame = a
	var blend: float = clampf((time-cache.times[a]) / (cache.times[a+1]-cache.times[a]), 0.0, 1.0)
	shader_material.set_shader_parameter("frame_blend", blend)
	shader_material.set_shader_parameter("camera_near", camera.near)
	var model_view := camera.global_transform.affine_inverse() * global_transform
	for i in range(cache.count):
		var p: Vector3 = cache.position_at(a, i).lerp(cache.position_at(a+1, i), blend)
		depths[i] = (model_view * p).z
	order.sort_custom(func(left: int, right: int) -> bool:
		return depths[left] < depths[right] if depths[left] != depths[right] else left < right)
	for slot in range(cache.count):
		# Compatibility packs custom values into half floats: split identity into exact bytes.
		instance_buffer[slot*16+12] = float(order[slot] % 256)
		instance_buffer[slot*16+13] = float(order[slot] / 256)
	multimesh.buffer = instance_buffer
