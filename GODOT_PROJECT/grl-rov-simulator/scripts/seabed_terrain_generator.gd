extends Node
## Procedurally builds gentle seabed terrain (a displaced visual mesh
## plus a matching HeightMapShape3D collision) once at load time -- not
## per-frame, a one-time cost. Height comes from a sum of two cheap sine
## waves rather than true Perlin noise, since the variation is meant to
## be subtle (small mounds/undulations, nothing dramatic).
##
## A separate, generously deep flat CollisionShape3D (see
## SafetyFloorCollisionShape3D in the scene) stays in place below the
## heightmap as a fallback -- if the heightmap collision ever has an
## edge-case gap, the ROV lands on the safety floor a little low rather
## than falling through the world indefinitely, given this project's
## prior history with seabed tunneling.
##
## A handful of small debris/rock meshes are scattered on top of the
## terrain purely for visual/navigational reference -- no collision of
## their own, not interactive.

@export var terrain_size: float = 900.0
@export var resolution: int = 64
@export var height_amplitude: float = 0.6
@export var mesh_instance_path: NodePath
@export var collision_shape_path: NodePath
@export var debris_container_path: NodePath

const DEBRIS_COUNT: int = 12
const DEBRIS_SPREAD: float = 400.0
const DEBRIS_SEED: int = 12345


func _ready() -> void:
	var heights: PackedFloat32Array = _generate_heightmap()
	_build_mesh(heights)
	_build_collision(heights)
	_scatter_debris()


## Deterministic height function, in world units relative to the
## terrain's own center. Two octaves of sine/cosine give a gentle,
## irregular-looking undulation without needing real noise.
func height_at(wx: float, wz: float) -> float:
	return height_amplitude * (
		sin(wx * 0.02) * cos(wz * 0.017) * 0.6
		+ sin(wx * 0.045 + 1.7) * sin(wz * 0.038) * 0.4
	)


func _generate_heightmap() -> PackedFloat32Array:
	var heights := PackedFloat32Array()
	heights.resize(resolution * resolution)
	var half: float = terrain_size / 2.0
	for row in range(resolution):
		var wz: float = -half + (float(row) / float(resolution - 1)) * terrain_size
		for col in range(resolution):
			var wx: float = -half + (float(col) / float(resolution - 1)) * terrain_size
			heights[row * resolution + col] = height_at(wx, wz)
	return heights


func _build_mesh(heights: PackedFloat32Array) -> void:
	var st := SurfaceTool.new()
	st.begin(Mesh.PRIMITIVE_TRIANGLES)
	var half: float = terrain_size / 2.0

	for row in range(resolution - 1):
		for col in range(resolution - 1):
			var wx0: float = -half + (float(col) / float(resolution - 1)) * terrain_size
			var wx1: float = -half + (float(col + 1) / float(resolution - 1)) * terrain_size
			var wz0: float = -half + (float(row) / float(resolution - 1)) * terrain_size
			var wz1: float = -half + (float(row + 1) / float(resolution - 1)) * terrain_size

			var h00: float = heights[row * resolution + col]
			var h10: float = heights[row * resolution + col + 1]
			var h01: float = heights[(row + 1) * resolution + col]
			var h11: float = heights[(row + 1) * resolution + col + 1]

			var p00 := Vector3(wx0, h00, wz0)
			var p10 := Vector3(wx1, h10, wz0)
			var p01 := Vector3(wx0, h01, wz1)
			var p11 := Vector3(wx1, h11, wz1)

			st.add_vertex(p00)
			st.add_vertex(p11)
			st.add_vertex(p10)

			st.add_vertex(p00)
			st.add_vertex(p01)
			st.add_vertex(p11)

	st.generate_normals()
	var mesh_instance: MeshInstance3D = get_node(mesh_instance_path)
	mesh_instance.mesh = st.commit()


func _build_collision(heights: PackedFloat32Array) -> void:
	var shape := HeightMapShape3D.new()
	shape.map_width = resolution
	shape.map_depth = resolution
	shape.map_data = heights

	var collision_shape: CollisionShape3D = get_node(collision_shape_path)
	collision_shape.shape = shape
	var cell_size: float = terrain_size / float(resolution - 1)
	collision_shape.scale = Vector3(cell_size, 1.0, cell_size)


func _scatter_debris() -> void:
	var container: Node3D = get_node(debris_container_path)
	var rng := RandomNumberGenerator.new()
	rng.seed = DEBRIS_SEED

	for i in range(DEBRIS_COUNT):
		var x: float = rng.randf_range(-DEBRIS_SPREAD, DEBRIS_SPREAD)
		var z: float = rng.randf_range(-DEBRIS_SPREAD, DEBRIS_SPREAD)
		var ground_y: float = height_at(x, z)

		var mesh := BoxMesh.new()
		var base_size: float = rng.randf_range(0.5, 1.8)
		mesh.size = Vector3(
			base_size,
			base_size * rng.randf_range(0.4, 0.8),
			base_size * rng.randf_range(0.6, 1.2)
		)

		var debris := MeshInstance3D.new()
		debris.mesh = mesh
		debris.position = Vector3(x, ground_y + mesh.size.y / 2.0, z)
		debris.rotation.y = rng.randf_range(0.0, TAU)
		container.add_child(debris)
