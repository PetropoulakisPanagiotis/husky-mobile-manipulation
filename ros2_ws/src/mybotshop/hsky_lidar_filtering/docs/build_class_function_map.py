#!/usr/bin/env python3
"""Rebuild the instance map and its metadata, preserving Actual Filtering Flow.

Run from the family directory: python3 docs/build_class_function_map.py
The HTML contains the canonical Class descriptions and the separate Flow view.
Positions below describe object instances, not additional ROS processes/packages.
Standalone exports are written under ignored local/exports/.
"""

from copy import deepcopy
from html import escape
import json
from pathlib import Path
import re

DOCS = Path(__file__).resolve().parent
ROOT = DOCS.parent
PAGE = DOCS / 'class_function_map.html'
EXPORTS = DOCS / 'local' / 'exports'
html = PAGE.read_text()
data = json.loads(re.search(r'<script id="map-data" type="application/json">(.*?)</script>', html, re.S)[1])
types = data.get('classDefinitions', deepcopy(data['nodes']))
old_nodes = deepcopy(data['nodes'])
ROS = 'hsky_self_filtering_ros'
CORE = 'hsky_self_filtering_core'
FUSION = 'hsky_lidar_fusion'
OBSTACLE = 'hsky_obstacle_filtering'
ENVELOPE = 'hsky_robot_envelope'
W, H = 1480, 2250
nodes, boxes, edges, routes, clusters = {}, {}, [], [], []


def local(package, relative):
    base = Path('../..') if package == ENVELOPE else Path('..')
    return (base / package / relative).as_posix()


def add(key, process, class_id, instance, box, lines, detail, *, name=None,
        package=None, path=None, methods=None, fields=None, kind=None):
    node = deepcopy(types.get(class_id, {}))
    node.update(process=process, class_id=class_id, instance=instance)
    for field, value in [('name', name), ('package', package), ('path', path),
                         ('methods', methods), ('fields', fields), ('kind', kind)]:
        if value is not None:
            node[field] = value
    node.setdefault('methods', [])
    node.setdefault('fields', [])
    node.setdefault('role', 'Free functions' if node.get('kind') == 'functions' else
                    'Startup configuration / Launch' if node.get('kind') == 'config' else
                    'Object instance')
    node['description'] = detail
    node['display_lines'] = lines
    nodes[key] = node
    boxes[key] = box


def edge(source, target, kind, label, points, *, texts=()):
    edges.append([source, target, kind, label])
    routes.append({'points': points, 'texts': texts})


def cluster(key, kind, box, title, subtitle='', package=None, process=None):
    clusters.append(dict(id=key, kind=kind, box=box, title=title,
                         subtitle=subtitle, package=package, process=process))


# A single configuration source, with each caller inside its source Package.
cluster('envelope', 'package', (24, 52, 680, 174), ENVELOPE,
        'Shared configuration · startup only', ENVELOPE, 'shared')
cluster('sensor_launch', 'package', (752, 52, 350, 174), ROS,
        'Launch · startup only', ROS, 'shared')
cluster('obstacle_launch', 'package', (1120, 52, 336, 174), OBSTACLE,
        'Launch · startup only', OBSTACLE, 'shared')
add('shared_Yaml', 'shared', 'EnvelopeYaml', 'shared definition', (44, 116, 284, 74),
    ['robot_envelope.yaml'], 'The single source of static robot Bounds and Margin settings. It supplies the values for the Hokuyo static Box, the post-Fusion Envelope check, and the Navigation Footprint. Ouster uses selected URDF Arm/Gripper Collision geometry and does not read or append this vehicle Envelope.',
    name='robot_envelope.yaml', package=ENVELOPE,
    path=local(ENVELOPE, 'config/robot_envelope.yaml'), kind='config',
    methods=['bounds', 'margins.self_filter / planning'], fields=['Single source of robot Bounds / Margin settings'])
add('shared_Envelope', 'shared', 'RobotEnvelope', 'Python config value', (376, 116, 306, 74),
    ['load_envelope() → RobotEnvelope'], 'Hokuyo Launch and the shared margin reference marker use the same box. X/Y margins expand the sides and the signed Z offset sets the top. Obstacle Launch requests nominal bounds. Both load the shared YAML at startup. RobotEnvelope is a Python configuration value, not a runtime object shared between C++ processes. Bounds are not distributed through a Topic here. The Ouster Launch branch does not read the Envelope.',
    name='RobotEnvelope / load_envelope()', package=ENVELOPE,
    path=local(ENVELOPE, 'hsky_robot_envelope/envelope.py'), kind='config',
    methods=['load_envelope()', "RobotEnvelope.bounds_3d('self_filter')", "RobotEnvelope.bounds_3d()"], fields=['Python configuration value used during Launch; no shared C++ object'])
add('shared_OusterLaunch', 'shared', 'OusterLaunch', 'sensor=ouster', (772, 116, 144, 74),
    ['self_filter', '.launch.py'], 'The Ouster branch of the same Launch file first resolves the active configuration and Description/XArm inputs to existing absolute file paths, then injects robot_description. Absolute paths, ~, package:// URIs, and paths relative to the CWD are supported; missing files raise an error. It retains the selected Arm/Gripper and optional Wrist Camera Collision geometry without reading or appending the shared Envelope. filter_frame uses the Ouster configuration default.',
    name='self_filter.launch.py', package=ROS, path=local(ROS, 'launch/self_filter.launch.py'),
    kind='config', methods=['_launch_setup(context)', 'resolve_platform_file(...)'],
    fields=['sensor=ouster branch', 'inject robot_description', 'selected URDF Arm/Gripper + optional Wrist Camera Collision'])
add('shared_HokuyoLaunch', 'shared', 'HokuyoLaunch', 'sensor=hokuyo', (938, 116, 144, 74),
    ['self_filter', '.launch.py'], 'The Hokuyo branch of the same Launch file checks the active Filter/Envelope files and resolves them to absolute paths. An empty Envelope input selects the shared default file. It reads the shared Envelope and injects filter_frame and attached_boxes.vehicle_envelope.*. The Hokuyo box uses padded X/Y bounds and a top face at bounds.zmax + margins.self_filter.z. The RViz CUBE uses the same collision body. Files for disabled Sensor branches are not checked.',
    name='self_filter.launch.py', package=ROS, path=local(ROS, 'launch/self_filter.launch.py'),
    kind='config', methods=['_launch_setup(context)', 'resolve_platform_file(...)'],
    fields=['sensor=hokuyo branch', 'inject filter_frame', 'inject attached_boxes.vehicle_envelope.*'])
add('shared_ObstacleLaunch', 'shared', 'ObstacleLaunch', 'startup caller', (1140, 116, 296, 74),
    ['pointcloud_obstacle_filter', '.launch.py'], 'Checks config_file and the shared Envelope file only when the Obstacle branch is enabled. Absolute paths, ~, package:// URIs, and paths relative to the CWD resolve to existing absolute files. config_file must not be empty; an empty Envelope input selects the shared default file. It injects filter_frame and nominal envelope.min/max. The composition can supply obstacle_cloud_topic to match the Navigation consumer. The C++ Pipeline retains the Bounds arrays without calling Python per frame or applying Margin again.',
    name='pointcloud_obstacle_filter.launch.py', package=OBSTACLE,
    path=local(OBSTACLE, 'launch/pointcloud_obstacle_filter.launch.py'), kind='config',
    methods=['_launch_setup(context)', 'resolve_platform_file(...)'], fields=['inject filter_frame', 'inject envelope.min / max'])
edge('shared_Yaml', 'shared_Envelope', 'startup', 'read the single Bounds / Margin definition', [(328, 153), (376, 153)])
edge('shared_Envelope', 'shared_HokuyoLaunch', 'startup', "load_envelope() / bounds_3d('self_filter')", [(620, 116), (620, 108), (1010, 108), (1010, 116)])
edge('shared_Envelope', 'shared_ObstacleLaunch', 'startup', "load_envelope() / bounds_3d()", [(620, 116), (620, 108), (1288, 108), (1288, 116)])

# The same Class is instantiated independently in the two Sensor processes.
for sensor, x, frontend, adapter in [('ouster', 0, 'PCFront', 'PCAdapter'),
                                     ('hokuyo', 728, 'LSFront', 'LSAdapter')]:
    p = lambda name: sensor + '_' + name
    label = 'Ouster' if sensor == 'ouster' else 'Hokuyo'
    exe = 'pointcloud_self_filter_node' if sensor == 'ouster' else 'laserscan_self_filter_node'
    outer_width = 680 if sensor == 'ouster' else 704
    cluster(sensor, 'process', (24 + x, 282, outer_width, 922), label + ' instance',
            '/' + sensor + '_self_filter · ' + exe, process=sensor)
    cluster(sensor + '_ros', 'package', (40 + x, 344, outer_width - 32, 354), ROS,
            package=ROS, process=sensor)
    cluster(sensor + '_core', 'package', (40 + x, 726, outer_width - 32, 442), CORE,
            package=CORE, process=sensor)
    b = lambda y, right=False, height=76: (x + (388 if right else 52), y,
                                         288 if right else 300, height)
    add(p('Host'), sensor, 'Host', 'node', b(382), ['SelfFilterNodeHost', 'initialize() · once'],
        f'The ROS Node for this {label} instance. It owns its ConfigManager, TF Buffer/Listener, Ros2TransformProvider, HealthTracker/Diagnostics, and concrete Frontend for their full lifetime. Initialization calls buildCollisionBodies() once and transfers the Bodies to the Adapter / Core through Frontend.start(). The Host does not retain the Model.',
        fields=['config_manager_ : owns', 'frontend_ : owns one concrete implementation',
                'transform_provider_ / tf_buffer_ / tf_listener_ : owns',
                'health_tracker_ / diagnostic_updater_ : owns'])
    add(p('Config'), sensor, 'Config', 'config_manager_', b(382, True), ['ConfigManager', 'loadParameters() · startup'],
        f'The independent parameter manager for {label}. It validates and normalizes parameters at startup, writes the effective values back to ROS, and retains the parameter Callback for the lifetime of the Host. Changes to loaded settings are rejected; assigning the same value is allowed. use_sim_time and other components retain their own parameter policies. Core receives validated configuration.')
    add(p(frontend), sensor, frontend, 'frontend_', b(492),
        [types[frontend]['name'], 'cloudCallback()' if sensor == 'ouster' else 'scanCallback()'],
        types[frontend]['description'] + f' This object borrows only the Host belonging to {label}. It is held through the FilterFrontend interface; the interface is not a separate instance.',
        fields=['implements FilterFrontend', 'host_ : borrows this process Host',
                'frame_adapter_ / timestamp_guard_ : owns', 'Subscriptions / Publishers : owns'])
    add(p('ROSTF'), sensor, 'ROSTF', 'transform_provider_', b(492, True),
        ['Ros2TransformProvider', 'implements TransformProvider'],
        f'The independent TF Provider for {label}, borrowing the TF Buffer from the same Host. Pipeline and MaskFilter borrow this concrete object through the TransformProvider interface. They do not use TF resources belonging to the other Sensor or to Fusion.')
    add(p(adapter), sensor, adapter, 'frame_adapter_', b(602),
        (['TypedPointCloudFrameAdapter', '<PointT> · processMessage()'] if sensor == 'ouster' else [types[adapter]['name'], 'processMessage()']),
        types[adapter]['description'] + (' The simulation preset uses pcl::PointXYZ. It is held through the PointCloudFrameAdapter interface. This Adapter directly owns both the Voxel Selector and the Frame Pipeline.' if sensor == 'ouster' else ' It is held through the LaserScanFrameAdapter interface and directly borrows this Host\'s TF Buffer for optional Motion Compensation.'),
        fields=types[adapter]['fields'] + (['implements PointCloudFrameAdapter'] if sensor == 'ouster' else ['implements LaserScanFrameAdapter', 'tf_buffer_ : borrows this Host Buffer']))
    if sensor == 'hokuyo':
        add(p('Projection'), sensor, 'Projection', 'laser_projection_', b(602, True),
            ['LaserGeometryProjection', 'implements LaserScanProjection'],
            'Owned independently by the Hokuyo Adapter. projector_ is a laser_geometry::LaserProjection. By default it projects the Raw Scan to calculate the Robot Mask, and the Cloud output reuses the Pipeline filtered_cloud. transformLaserScanToPointCloud() is applied to the Filtered Scan only when optional MC is enabled.',
            name='LaserGeometryProjection', package=ROS,
            path=local(ROS, 'src/frontends/laserscan/laserscan_frame_adapter.cpp'),
            methods=['projectLaser()', 'transformLaserScanToPointCloud()'],
            fields=['implements LaserScanProjection', 'projector_ : owns laser_geometry::LaserProjection'])
    add(p('SelfPipeline'), sensor, 'SelfPipeline', 'frame_pipeline_', b(774, height=70),
        (['SelfFilterFramePipeline<PointT>', 'processFrame()'] if sensor == 'ouster' else ['SelfFilterFramePipeline', 'PointXYZ · processFrame()']),
        f'The Pipeline for this {label} instance. It receives validated configuration and takes ownership of the Bodies. It borrows the TF Provider from the same instance, performs Frame / TF conversion, and calls MaskFilter. It is a Core object within the process, not an additional ROS Node.',
        name='SelfFilterFramePipeline<PointT>' if sensor == 'ouster' else 'SelfFilterFramePipeline<pcl::PointXYZ>')
    if sensor == 'ouster':
        model_detail = (
            'Built once at startup. 1. parseUrdfModel() parses robot_description. '
            '2. resolveUrdfLinkExpansions() selects Arm/Gripper and existing optional Wrist Camera '
            'Collision geometry using include_links, optional_include_links, and exclude_links, '
            'and resolves the default and per-Link Scale and Padding. '
            '3. buildCollisionBodiesFromUrdfModel() visits each Collision. A Primitive directly '
            'produces a Shape. For a Mesh, loadMeshTriangleSoup() reads triangle vertices from '
            'the resource, createMeshFromVertices() creates the Mesh Shape, and URDF Mesh Scale is applied. '
            '4. createExpandedBodyFromShape() creates a Body and applies that Link\'s Scale/Padding. '
            '5. It records CollisionBody{parent_frame=Link Name, pose_in_parent=Collision Origin, body}. '
            '6. CollisionBodies are transferred through the Frontend / Adapter to CheckGroup, which owns them. '
            'The SIM PointCloudFrontend also builds a VisualRayModel from the selected URDF visuals. Per frame, '
            'CheckGroup.updateFromTransforms() updates existing Body Poses and query Bounds from TF; '
            'it does not parse the URDF or read the Mesh again. '
            'These are startup free-function calls, not a separate Model Manager object.')
        model_methods = [
            'buildCollisionBodies(ModelSource)',
            'parseUrdfModel(robot_description)',
            'resolveUrdfLinkExpansions(urdf_model, source)',
            'buildCollisionBodiesFromUrdfModel(...)',
            'createShapeFromUrdfGeometry() → createShapeFromUrdfPrimitive() / createShapeFromUrdfMesh()',
            '[Mesh] loadMeshTriangleSoup() → createMeshFromVertices() → Mesh::applyMeshScale()',
            'createExpandedBodyFromShape() → createBodyFromShape() → applyExpansion()',
            '[ownership transfer] CheckGroup(CollisionBodies)']
    else:
        model_detail = (
            'Built once at startup from FrameAttachedBox Min/Max values that Launch computes '
            'from the shared robot_envelope.yaml. They include the shared Hokuyo sensor padding. '
            'no URDF is parsed and no Mesh is loaded. '
            'buildCollisionBodiesFromFrameAttachedBoxes() computes Size=Max−Min and Center=(Min+Max)/2 '
            'for each Box, creates a BoxShape, and calls createBodyFromShape() to create an exact '
            'OrientedBoxBody. It does not apply URDF Expansion or add Padding again. '
            'It then creates CollisionBody{parent_frame=Box Frame, pose_in_parent=Center, body} '
            'and transfers ownership through the Frontend / Adapter to CheckGroup. Per-frame TF '
            'updates only the existing Body Poses and query Bounds; it does not read the YAML '
            'or create Boxes again. These are startup free functions, not a separate Model Manager object.')
        model_methods = [
            'buildCollisionBodies(ModelSource)',
            'buildCollisionBodiesFromFrameAttachedBoxes(boxes)',
            'BoxShape(size_x, size_y, size_z)',
            'createBodyFromShape(box_shape)',
            '[ownership transfer] CheckGroup(CollisionBodies)']
    add(p('ModelBuild'), sensor, 'ModelBuild', 'startup free function', b(774, True, 70),
        ['buildCollisionBodies()', 'URDF Arm / Gripper' if sensor == 'ouster' else 'Envelope Box · default'],
        model_detail,
        name='buildCollisionBodies()', package=CORE, path=local(CORE, 'src/model/collision_body.cpp'),
        kind='functions', methods=model_methods, fields=[])
    add(p('Mask'), sensor, 'Mask', 'mask_filter_', b(880, height=70),
        ['MaskFilter<PointT>' if sensor == 'ouster' else 'MaskFilter<PointXYZ>', 'processFilter()'],
        f'The MaskFilter for this {label} instance. It owns CheckGroup and Calculator and borrows this instance\'s TF Provider. It updates Body TF, classifies Geometry states, and applies the Mask Policy in that order, returning a single keep_mask aligned with the input.',
        name='MaskFilter<PointT>' if sensor == 'ouster' else 'MaskFilter<pcl::PointXYZ>')
    if sensor == 'ouster':
        nodes[p('Mask')]['description'] += (' In SIM, classifyVisualReturns() checks points outside the collision bodies '
                                            'against the first visible URDF surface at the sampled ray and cloud timestamp.')
        nodes[p('Mask')]['methods'].append('classifyVisualReturns() → VisualRayModel::firstHit()')
    if sensor == 'ouster':
        add(p('RepVoxel'), sensor, 'RepVoxel', 'first_point_voxel_', b(880, True, 70),
            ['FirstPointVoxelDownsampler', 'selectMask() · enabled only'],
            'Owned directly by the Ouster Adapter alongside frame_pipeline_. The object always exists; downsampling.enabled controls whether selectMask() is called. The default is true: it uses original source XYZ, double-precision source_to_filter, and the Core keep_mask with 5 cm / Min 2, retaining the first complete original Record. When false, this algorithm is skipped and the Adapter publishes the same message content as the Self-Filtered Cloud on points_downsampled; SelfFilter remains active. Fusion, MOLA, and OctoMap all read that Topic. This switch does not control Voxel II or ROI.')
    add(p('Group'), sensor, 'Group', 'check_group_', b(986, height=70),
        ['CheckGroup', 'updateFromTransforms()'],
        f'The CheckGroup for this {label} instance. It owns units_ and the Body of each CheckUnit, updating Body Poses and the Bounds used to accelerate queries each frame. Its Geometry and TF state are independent of the other Sensor.')
    add(p('Calculator'), sensor, 'Calculator', 'mask_calculator_', b(986, True, 70),
        (['FilterMaskCalculator<PointT>', 'computeMask()'] if sensor == 'ouster' else ['FilterMaskCalculator', 'PointXYZ · computeMask()']),
        f'The Calculator for this {label} instance. It borrows only the CheckGroup owned by the same MaskFilter, without copying the Model, and performs Containment / Intersection queries.',
        name='FilterMaskCalculator<PointT>' if sensor == 'ouster' else 'FilterMaskCalculator<pcl::PointXYZ>')
    add(p('Bodies'), sensor, 'Bodies', 'units_[i].body', (52 + x, 1092, 624, 64),
        ['Body · collision geometry / copied Shape dimensions'],
        'CheckGroup owns each Body through its CheckUnit for the full runtime. Model construction reads or copies dimensions from a Shape; each Body then owns its query data and Pose. There is no additional retained Shape instance.' + (' Ouster Bodies come from the preset-selected URDF Arm/Gripper and optional Wrist Camera Collision geometry, retaining per-Link Padding. They do not include a static vehicle Envelope.' if sensor == 'ouster' else ' The default Hokuyo FrameAttachedBox values come from the shared Envelope at startup. The Hokuyo box uses padded X/Y bounds and a top face at bounds.zmax + margins.self_filter.z. The RViz CUBE uses the same collision body. A generic Body is not a second Robot Envelope configuration.'),
        name='Body collision geometry', package=CORE,
        path=local(CORE, 'include/hsky_self_filtering_core/geometry/body.h'),
        methods=['containsPoint()', 'intersectsRay()', 'setPose()'],
        fields=['CheckGroup.units_ → CheckUnit.body : unique_ptr<Body>',
                'Body copies Shape dimensions at model construction',
                'selected URDF Arm/Gripper + optional Wrist Camera Collision' if sensor == 'ouster' else 'FrameAttachedBox : exact shared Envelope bounds',
                'Per-link URDF Padding retained' if sensor == 'ouster' else 'No second static robot dimension source'])

    edge(p('Host'), p('Config'), 'owns', 'config_manager_; initialize() → loadParameters()', [(352+x,420),(388+x,420)])
    edge(p('Host'), p(frontend), 'owns', 'frontend_; initialize() → start() once', [(202+x,458),(202+x,492)])
    edge(p(frontend), p('Host'), 'borrows', 'host_; reportPublished() / reportDropped()', [(352+x,516),(368+x,516),(368+x,444),(352+x,444)])
    edge(p('Host'), p('ROSTF'), 'owns', 'transform_provider_; tf_buffer_ / tf_listener_ remain Host members', [(330+x,458),(330+x,478),(532+x,478),(532+x,492)])
    edge(p(frontend), p(adapter), 'owns', 'frame_adapter_; Callback → processMessage()', [(202+x,568),(202+x,602)])
    edge(p(adapter), p('SelfPipeline'), 'owns', 'frame_pipeline_; processMessage() → processFrame()', [(306+x,678),(306+x,774)])
    edge(p('SelfPipeline'), p('Mask'), 'owns', 'mask_filter_; processFrame() → processFilter()', [(202+x,844),(202+x,880)])
    edge(p('Mask'), p('Group'), 'owns', 'check_group_; processFilter() → updateFromTransforms()', [(202+x,950),(202+x,986)])
    edge(p('Mask'), p('Calculator'), 'owns', 'mask_calculator_; processFilter() → computeMask()', [(330+x,950),(330+x,970),(532+x,970),(532+x,986)])
    edge(p('Calculator'), p('Group'), 'borrows', 'same check_group_ : read-only queries', [(388+x,1022),(352+x,1022)])
    edge(p('Group'), p('Bodies'), 'owns', 'units_[i].body; unique collision geometry', [(202+x,1056),(202+x,1092)])
    edge(p('SelfPipeline'), p('ROSTF'), 'borrows', 'transform_provider_; lookupTransform()', [(352+x,804),(360+x,804),(360+x,530),(388+x,530)])
    edge(p('Mask'), p('ROSTF'), 'borrows', 'tf_provider_; same instance TransformProvider reference', [(352+x,918),(380+x,918),(380+x,550),(388+x,550)])
    edge(p('Host'), p('ModelBuild'), 'calls', 'initialize() → buildCollisionBodies(parameters.model_source); once', [(330+x,382),(330+x,366),(700+x,366),(700+x,810),(676+x,810)])
    edge(p('ModelBuild'), p('Bodies'), 'calls', 'construct → move through Frontend / Adapter → CheckGroup; startup', [(676+x,830),(694+x,830),(694+x,1124),(676+x,1124)])
    if sensor == 'ouster':
        edge(p(adapter), p('RepVoxel'), 'owns', 'first_point_voxel_; enabled=true gates selectMask() using the same Core keep_mask', [(352+x,640),(374+x,640),(374+x,862),(532+x,862),(532+x,880)])
    else:
        edge(p(adapter), p('Projection'), 'owns', 'laser_projection_; projectLaser() / optional transformLaserScanToPointCloud()', [(352+x,640),(388+x,640)])

edge('shared_OusterLaunch', 'ouster_Config', 'startup', 'URDF robot_description; selected Arm/Gripper; filter_frame uses configured default', [(844,190),(844,254),(532,254),(532,382)])
edge('shared_HokuyoLaunch', 'hokuyo_Config', 'startup', 'attached_boxes.vehicle_envelope.* + filter_frame', [(1010,190),(1010,254),(1260,254),(1260,382)])

# Fusion owns its synchronization and TF resources. Free functions are not an object.
cluster('fusion', 'process', (24,1370,1432,330), 'Fusion instance',
        '/lidar_fusion · lidar_fusion_node', process='fusion')
cluster('fusion_pkg', 'package', (40,1426,1400,252), FUSION, package=FUSION, process='fusion')
add('fusion_Fusion', 'fusion', 'Fusion', 'node', (52,1464,624,148),
    ['PointCloudFusionNode', 'fusionCallback() → transformFiniteCloud()',
     'owns Subscribers / Synchronizer / TF / Publisher', 'watchdogCallback() · independent Timer'],
    types['Fusion']['description'] + ' Watchdog is a method of this Node, not a separate Class.')
add('fusion_FusionFunctions', 'fusion', 'FusionFunctions', 'free functions', (816,1464,612,148),
    ['fusion_core.hpp · Free Functions', 'transformFiniteCloud() → readPointCloud2Xyz()', 'concatenateClouds()'],
    types['FusionFunctions']['description'])
edge('fusion_Fusion', 'fusion_FusionFunctions', 'calls_runtime', 'fusionCallback() → transformFiniteCloud() → readPointCloud2Xyz(); then concatenateClouds()', [(676,1538),(816,1538)], texts=[(698,1524,'calls')])

# Obstacle cleanup remains an independent Package / Process.
cluster('obstacle', 'process', (24,1810,1432,374), 'Obstacle Filter instance',
        '/pointcloud_obstacle_filter · pointcloud_obstacle_filter_node', process='obstacle')
cluster('obstacle_pkg', 'package', (40,1866,1400,296), OBSTACLE, package=OBSTACLE, process='obstacle')
add('obstacle_ObstacleNode', 'obstacle', 'ObstacleNode', 'node', (52,1918,300,92),
    ['PointCloudObstacleFilterNode', 'check names → decode XYZ', 'PUB points_obstacles'], types['ObstacleNode']['description'])
add('obstacle_ObstaclePipeline', 'obstacle', 'ObstaclePipeline', 'pipeline_', (430,1918,300,92),
    ['ObstacleFilterPipeline', 'process()', 'Envelope → ROI / Height → Voxel II'],
    types['ObstaclePipeline']['description'] + ' The Envelope check uses the Pipeline\'s own nominal min/max arrays with inclusive bounds; there is no separate Envelope Filter object.')
add('obstacle_ROI', 'obstacle', 'ROI', 'roi_height_filter_', (816,1918,612,92),
    ['RoiHeightFilter', 'accepts() · Finite + ROI + Height / one traversal'], types['ROI']['description'])
add('obstacle_Centroid', 'obstacle', 'Centroid', 'centroid_voxel_', (816,2040,612,92),
    ['CentroidVoxelDownsampler<PointXYZ>', 'process() · Voxel II · Centroid · 5 cm / Min 1'], types['Centroid']['description'])
edge('obstacle_ObstacleNode','obstacle_ObstaclePipeline','owns','pipeline_; cloudCallback() → process()',[(352,1964),(430,1964)])
edge('obstacle_ObstaclePipeline','obstacle_ROI','owns','roi_height_filter_; process() → accepts()',[(730,1964),(816,1964)])
edge('obstacle_ObstaclePipeline','obstacle_Centroid','owns','centroid_voxel_; process() → process() after ROI / Height',[(580,2010),(580,2086),(816,2086)])
edge('shared_ObstacleLaunch','obstacle_ObstacleNode','startup','Merged Topic from Fusion; filter_frame + envelope.min / max; startup only',[(1436,153),(1468,153),(1468,1768),(16,1768),(16,1964),(52,1964)])

# The only three cross-process links: ROS messages, never C++ object references.
edge('ouster_PCFront','fusion_Fusion','topic','sensors/lidar/ouster/points_downsampled (default)\nPointCloud2; in the composed launch, Fusion follows output_topic from the local Ouster filter preset',
     [(52,548),(12,548),(12,1250),(350,1250),(350,1464)],
     texts=[(32,1236,'sensors/lidar/ouster/points_downsampled'),(32,1274,'Voxel I on/off · also → MOLA / OctoMap')])
edge('hokuyo_LSFront','fusion_Fusion','topic','sensors/lidar/hokuyo/points_self_filtered (default)\nPointCloud2; in the composed launch, Fusion follows output_cloud_topic from the local Hokuyo filter preset',
     [(780,548),(740,548),(740,1304),(620,1304),(620,1464)],
     texts=[(770,1288,'sensors/lidar/hokuyo/points_self_filtered'),(770,1310,'PointCloud2 · independent Filtered Scan output')])
edge('fusion_Fusion','obstacle_ObstacleNode','topic','sensors/lidar/fused/points_merged (default)\nThe composed launch connects the Obstacle Filter to the configured Fusion output. XYZ PointCloud2; base_footprint; timestamp aligned through odom.',
     [(330,1612),(330,1712),(740,1712),(740,1906),(330,1906),(330,1918)],
     texts=[(350,1730,'sensors/lidar/fused/points_merged'),(350,1752,'XYZ PointCloud2 · base_footprint')])

# Preserve Flow text/operations exactly; only resolve each implementation to its instance.
def resolve_old(process, key):
    original = old_nodes.get(key, {}).get('class_id', key)
    result = process + '_' + original
    if result not in nodes:
        raise KeyError((process, key, original))
    return result

for step in data['steps'].values():
    step['node'] = resolve_old(step['process'], step['node'])
    for implementation in step['implementations']:
        implementation['node'] = resolve_old(step['process'], implementation['node'])
for process, value in data['processes'].items():
    value['node'] = resolve_old(process, value['node'])
data.update(nodes=nodes, edges=edges, classDefinitions=types, instanceClusters=clusters,
            source_root='..')


def text(x,y,value,size=14,cls=''):
    return f'<text x="{x}" y="{y}" font-size="{size}" class="{cls}">{escape(value)}</text>'


# SVG coordinates are explicit so package and instance boundaries remain stable.
parts = [f'<svg id="class-svg" xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" role="img" aria-labelledby="instance-title instance-description">',
 '<title id="instance-title">Per-instance Class and function relationships</title>',
 '<desc id="instance-description">Ouster and Hokuyo each own independent ROS and Core objects. Ouster masks selected URDF Arm/Gripper and optional Wrist Camera Collision. Shared Envelope is injected at startup only for Hokuyo and Obstacle Filter. Their PointCloud2 Topics feed Fusion, then Obstacle Filter. Package boundaries show source ownership.</desc>',
 '''<defs>
 <marker id="instance-arrow" markerWidth="8" markerHeight="8" refX="7" refY="4" orient="auto" markerUnits="userSpaceOnUse"><path d="M0 0L8 4L0 8Z" fill="#a6b8ce"/></marker>
 <marker id="instance-diamond" markerWidth="10" markerHeight="8" refX="0" refY="4" orient="auto" markerUnits="userSpaceOnUse"><path d="M0 4L5 0L10 4L5 8Z" fill="#a6b8ce"/></marker>
 <marker id="instance-topic-arrow" markerWidth="10" markerHeight="10" refX="9" refY="5" orient="auto" markerUnits="userSpaceOnUse"><path d="M0 0L10 5L0 10Z" fill="#78d9b7"/></marker>
 <marker id="instance-startup-arrow" markerWidth="8" markerHeight="8" refX="7" refY="4" orient="auto" markerUnits="userSpaceOnUse"><path d="M0 0L8 4L0 8Z" fill="#d8b578"/></marker>
 <marker id="instance-call-arrow" markerWidth="8" markerHeight="8" refX="7" refY="4" orient="auto" markerUnits="userSpaceOnUse"><path d="M0 0L8 4L0 8Z" fill="#82c2ff"/></marker>
 </defs>
 <style>
 #class-svg text{fill:#e7eef9;font-family:system-ui,"Noto Sans CJK SC",sans-serif;pointer-events:none}
 #class-svg .muted{fill:#b1c0d2}#class-svg .process-title{fill:#e7eef9}#class-svg .pkg-title{fill:#acbdd5}
 #class-svg .process-frame{fill:#0e1927;stroke:#5b7089;stroke-width:1.2}
 #class-svg .package-frame{fill:#121f30;stroke:#60778f;stroke-width:1;stroke-dasharray:6 4}
 #class-svg .node-box{fill:#1b2c41;stroke:#59718d;stroke-width:1}
 #class-svg .node.functions .node-box{stroke-dasharray:3 3}#class-svg .node.config .node-box{fill:#24303c}
 #class-svg .instance-name{fill:#a8c7e9}#class-svg .node.chosen .node-box{stroke:#a5d5ff;stroke-width:2;fill:#294662}
 #class-svg .edge path{fill:none;stroke:#a6b8ce;stroke-width:1.35;marker-end:url(#instance-arrow)}
 #class-svg .edge.owns path{marker-start:url(#instance-diamond)}
 #class-svg .edge.borrows path{stroke:#9aabc3;stroke-dasharray:2 4}
 #class-svg .edge.startup path,#class-svg .edge.calls path{stroke:#d8b578;stroke-dasharray:6 4;marker-end:url(#instance-startup-arrow)}
 #class-svg .edge.calls_runtime path{stroke:#82c2ff;stroke-width:1.8;marker-end:url(#instance-call-arrow)}
 #class-svg .edge.topic path{stroke:#78d9b7;stroke-width:2.4;marker-end:url(#instance-topic-arrow)}
 #class-svg .edge.topic text{fill:#8be5c3}#class-svg .edge.startup text{fill:#e1c28d}
 #class-svg .edge.related path{stroke-width:2.4}#class-svg .edge.topic.related path{stroke:#a6f4d8;stroke-width:3}
 #class-svg .edge.startup.related path,#class-svg .edge.calls.related path{stroke:#f2d39d}
 </style>''',
 text(24,28,'Instance Classes & Calls',20),
 text(340,28,'Independent objects per Process · dashed = Package · Namespace omitted',15,'muted')]

for c in clusters:
    x,y,w,h=c['box']; cls=c['kind']
    parts.append(f'<g class="instance-cluster {cls}-cluster" id="cluster-{c["id"]}" data-package="{c["package"] or ""}" data-process="{c["process"]}"><rect class="{cls}-frame" x="{x}" y="{y}" width="{w}" height="{h}" rx="9"/>')
    parts.append(text(x+16,y+27,c['title'],20 if cls=='process' else 17,'process-title' if cls=='process' else 'pkg-title'))
    if c['subtitle']:
        parts.append(text(x+16,y+49,c['subtitle'],14,'muted'))
    parts.append('</g>')

for i,((a,b,kind,label),route) in enumerate(zip(edges,routes)):
    d='M'+'L'.join(f'{x} {y}' for x,y in route['points'])
    parts.append(f'<g id="edge-{i}" class="edge {kind} {"topic-link" if kind=="topic" else ""}" data-from="{a}" data-to="{b}" data-kind="{kind}"><title>{escape(label)}</title><path d="{d}"/>')
    for x,y,label_line in route['texts']:
        parts.append(text(x,y,label_line,14))
    parts.append('</g>')

for key,node in nodes.items():
    x,y,w,h=boxes[key];lines=node['display_lines'];kind=node.get('kind','class')
    parts.append(f'<g id="node-{key}" class="node {kind}" data-process="{node["process"]}" data-package="{node["package"]}"><title>{escape(node["instance"]+" : "+node["name"])}</title><rect class="node-box" x="{x}" y="{y}" width="{w}" height="{h}" rx="5"/>')
    parts.append(text(x+12,y+20,node['instance'],14,'instance-name'))
    for index,line in enumerate(lines):
        parts.append(text(x+12,y+42+index*21,line,16 if index==0 and w>=180 else 14))
    parts.append('</g>')
parts += [text(52,2221,'Final PUB: sensors/lidar/fused/points_obstacles · XYZ PointCloud2 · base_footprint',16,'instance-name'), '</svg>']
svg='\n'.join(parts)

# A DOT source records the same nodes, Package ranges and relationships.
dot=['// Generated by build_class_function_map.py. HTML/SVG use the explicit coordinates below.',
     'digraph instance_classes {', 'graph [layout=neato, overlap=false, splines=polyline, bgcolor="#0c131f"];',
     'node [shape=box, style=filled, fillcolor="#1b2c41", color="#59718d", fontcolor="#e7eef9", fontname="DejaVu Sans", fontsize=14, pin=true, fixedsize=true];',
     'edge [color="#a6b8ce", fontcolor="#b1c0d2", fontname="DejaVu Sans", fontsize=11];']
for c in [c for c in clusters if c['kind']=='process']:
    dot.append(f'subgraph cluster_{c["id"]} {{ label={json.dumps(c["title"])}; color="#5b7089";')
    for pkg in [p for p in clusters if p['kind']=='package' and p['process']==c['process']]:
        dot.append(f'subgraph cluster_{pkg["id"]} {{ label={json.dumps(pkg["title"])}; style=dashed; color="#60778f";')
        for key,n in nodes.items():
            if n['process']==c['process'] and n['package']==pkg['package']:
                x,y,w,h=boxes[key];label=n['instance']+'\n'+'\n'.join(n['display_lines'])
                dot.append(f'{key} [label={json.dumps(label, ensure_ascii=False)}, pos="{x+w/2},{H-y-h/2}!", width={w/72:.4f}, height={h/72:.4f}];')
        dot.append('}')
    dot.append('}')
for c in [c for c in clusters if c['process']=='shared']:
    dot.append(f'subgraph cluster_{c["id"]} {{ label={json.dumps(c["title"])}; style=dashed; color="#60778f";')
    for key,n in nodes.items():
        if n['process']=='shared' and n['package']==c['package']:
            x,y,w,h=boxes[key]
            label = n['instance'] + '\n' + '\n'.join(n['display_lines'])
            dot.append(f'{key} [label={json.dumps(label, ensure_ascii=False)}, pos="{x+w/2},{H-y-h/2}!", width={w/72:.4f}, height={h/72:.4f}];')
    dot.append('}')
for i,(a,b,kind,label) in enumerate(edges):
    attrs={'id':f'edge-{i}','tooltip':label}
    if kind=='owns': attrs.update(dir='both',arrowtail='diamond')
    if kind in ('startup','calls'): attrs.update(style='dashed',color='#d8b578')
    if kind=='borrows': attrs.update(style='dotted')
    if kind=='topic': attrs.update(color='#78d9b7',label=label,penwidth='2.4')
    if kind=='calls_runtime': attrs.update(color='#82c2ff')
    dot.append(f'{a} -> {b} ['+', '.join(k+'='+json.dumps(v, ensure_ascii=False) for k,v in attrs.items())+'];')
dot.append('}')

html=re.sub(r'<svg[^>]*id="class-svg".*?</svg>',lambda _:svg,html,count=1,flags=re.S)
html=re.sub(r'<script id="map-data" type="application/json">.*?</script>',
            lambda _:'<script id="map-data" type="application/json">'+json.dumps(data,ensure_ascii=False)+'</script>',html,count=1,flags=re.S)
PAGE.write_text(html)
EXPORTS.mkdir(parents=True, exist_ok=True)
(EXPORTS/'class_function_map.svg').write_text(svg+'\n')
(EXPORTS/'class_function_map.dot').write_text('\n'.join(dot)+'\n')
flow = re.search(r'<svg[^>]*id="flow-svg".*?</svg>', html, re.S).group(0)
(EXPORTS/'class_function_map_flow.svg').write_text(flow+'\n')
print(f'Built {len(nodes)} instance/function/config nodes, {len(edges)} relations, {len(clusters)} boundaries')
