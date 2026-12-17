extends PhysicalBoneSimulator3D

# refs to skeletons
@export var pose_source_skeleton: Skeleton3D = null;
@export var physical_skeleton : Skeleton3D = null;

# linear bones movement parameters
@export var linear_spring_stiffness: float = 140.0;
@export var linear_spring_damping: float = 15.0;
@export var max_linear_force: float = 60.0;

# angular bones movement parameters
@export var angular_spring_stiffness: float = 70.0;
@export var angular_spring_damping: float = 30.0;
@export var max_angular_force: float = 60.0;

var physics_bones: Array[Node] = [];

var last_delta: float = 0.0;
var has_updated_skeleton: bool = false;

func _ready() -> void:
	modification_processed.connect( _on_modification_processed );
	physics_bones = get_children().filter( func( x ): return x is PhysicalBone3D );
	physical_bones_start_simulation();

func _physics_process(delta: float) -> void:
	
	# get delta from last update
	# not sure if _on_modification_processed() called every frame, so better be safe than sorry :3
	if( has_updated_skeleton ):
		has_updated_skeleton = false;
		last_delta = 0.0;
	last_delta += delta;

func hookes_law( displacement: Vector3, current_velocity: Vector3, stiffness: float, damping: float) -> Vector3:
	return ( stiffness*displacement ) - ( damping*current_velocity );

# there we do all our updates
func _on_modification_processed() -> void:
	for b in physics_bones:
		var target_transform: Transform3D = pose_source_skeleton.global_transform*pose_source_skeleton.get_bone_global_pose( b.get_bone_id() );
		var current_transform: Transform3D = global_transform*physical_skeleton.get_bone_global_pose( b.get_bone_id() );
		
		# update bones positions
		var position_difference: Vector3 = target_transform.origin - current_transform.origin;
		if position_difference.length_squared() > 1.0:
			b.global_position = target_transform.origin;
		else:
			var force: Vector3 = hookes_law( position_difference, b.linear_velocity, linear_spring_stiffness, linear_spring_damping );
			force = force.limit_length( max_linear_force );
			b.linear_velocity += force*last_delta
		
		# update bones rotations
		var rotation_difference: Basis = target_transform.basis*current_transform.basis.inverse();
		var torque: Vector3 = hookes_law( rotation_difference.get_euler(), b.angular_velocity, angular_spring_stiffness, angular_spring_damping );
		torque = torque.limit_length( max_angular_force );
		b.angular_velocity += torque*last_delta;
	
	# mark that update is done
	has_updated_skeleton = true;
