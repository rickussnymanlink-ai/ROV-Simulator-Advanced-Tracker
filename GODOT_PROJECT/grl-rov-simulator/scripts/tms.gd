extends Node3D
## Tether Management System (TMS): a fixed cage the ROV docks inside at
## scene start. Placeholder box/cylinder geometry only -- built from
## the same BoxMesh_structure_plate/BoxMesh_structure_post primitives
## ManifoldStructure already uses, refined once reference photos/
## drawings are available.
##
## Two jobs only: publish this fixture's own transform into RovState
## once (RovState doesn't normally track full 3D transforms, but the
## tether system needs this anchor from both rov_controller.gd's
## taut-constraint math and this script's own line draw below -- see
## RovState.tms_anchor_transform), and redraw the visual tether line
## to the ROV's live position every frame. All the actual tether-
## length/docking behavior lives in rov_controller.gd's tether system
## instead -- it needs direct RigidBody3D access this script has no
## reason to have.

@export var rov_path: NodePath
@export var tether_line_path: NodePath

## Below this, anchor and ROV are close enough that direction is
## meaningless to compute -- hide the line rather than draw a
## degenerate sliver (this is also exactly the docked state).
const MIN_VISIBLE_LENGTH: float = 0.05

var _rov: Node3D
var _tether_line: MeshInstance3D
## Rebuilt every frame with two vertices -- deliberately NOT a rotated/
## scaled CylinderMesh. An earlier version stretched a unit CylinderMesh
## between the two points via a cross-product rotation basis and a
## non-uniform Basis.scaled(); that math checked out under hand
## verification (three independent ways) but still rendered as a line
## that fell short of the ROV in practice. Two raw vertices straight
## from the anchor/ROV positions -- no intermediate rotation or scale
## for a sign/axis convention to quietly get wrong -- are correct by
## construction instead of by proof, which is the safer bet for code
## that can't be visually iterated on in a headless sandbox.
var _tether_mesh: ImmediateMesh


func _ready() -> void:
	_rov = get_node(rov_path)
	_tether_line = get_node(tether_line_path)
	_tether_mesh = ImmediateMesh.new()
	_tether_line.mesh = _tether_mesh

	## Unshaded and a bright, saturated color -- depth_lighting_controller.gd
	## darkens ambient/fog with depth, which would otherwise dim an
	## ordinary lit material's default gray to near-invisible at any
	## real depth, on top of an ImmediateMesh line already being thin.
	var material := StandardMaterial3D.new()
	material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	material.albedo_color = Color(1.0, 0.85, 0.2, 1.0)
	_tether_line.material_override = material

	RovState.tms_anchor_transform = global_transform


func _process(_delta: float) -> void:
	var anchor: Vector3 = global_position
	var offset: Vector3 = _rov.global_position - anchor
	var length: float = offset.length()

	if length < MIN_VISIBLE_LENGTH:
		_tether_line.visible = false
		return
	_tether_line.visible = true

	## _tether_line sits at TMS's own origin (see scenes/main.tscn --
	## no local offset of its own), so in its local space the anchor is
	## simply the zero vector and the ROV is just its offset from the
	## anchor -- no world/local conversion needed either.
	_tether_mesh.clear_surfaces()
	_tether_mesh.surface_begin(Mesh.PRIMITIVE_LINES)
	_tether_mesh.surface_add_vertex(Vector3.ZERO)
	_tether_mesh.surface_add_vertex(offset)
	_tether_mesh.surface_end()
