"""Nav2 servers as components in one process per launch file, or as separate processes (composition:=false).

With ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST, Fast DDS looks for peers only in participant slots 0-31
    (one slot per process).
    Nav stack, ZEDs, and helpers filled all 32, so two later processes never found each other.
    One container per launch file frees a slot per extra server.
Components share their process's executor setup
    (component_container_isolated: one thread per component, as Nav2's own composed bringup),
    parameters and remappings as before.
    Python nodes can't be components and stay separate.
"""
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

COMPOSITION = LaunchConfiguration("composition")


def nav_nodes(container: str, specs: list[dict], condition=None) -> list:
    """Container holding specs as components (composition:=true), or one Node each.

    spec: package, plugin (component class), executable, name, and optional parameters and remappings.
    condition: extra condition for the whole group (e.g. safety:=true), as a substitution evaluating to true / false.
    """
    def when(composed: bool):
        base = IfCondition(COMPOSITION) if composed else UnlessCondition(COMPOSITION)
        if condition is None:
            return base
        expr = PythonExpression(["'", COMPOSITION, "' ", "==" if composed else "!=", " 'true' and '", condition,
                                 "' == 'true'"])
        return IfCondition(expr)

    container_node = ComposableNodeContainer(
        name=container, namespace="", package="rclcpp_components", executable="component_container_isolated",
        output="screen", condition=when(True),
        composable_node_descriptions=[
            ComposableNode(package=s["package"], plugin=s["plugin"], name=s["name"],
                           parameters=s.get("parameters", []), remappings=s.get("remappings", []))
            for s in specs])
    separate = [Node(package=s["package"], executable=s["executable"], name=s["name"], output="screen",
                     parameters=s.get("parameters", []), remappings=s.get("remappings", []), condition=when(False))
                for s in specs]
    return [container_node, *separate]


def lifecycle_manager(name: str, nodes: list[str]) -> dict:
    return {"package": "nav2_lifecycle_manager", "plugin": "nav2_lifecycle_manager::LifecycleManager",
            "executable": "lifecycle_manager", "name": name,
            "parameters": [{"autostart": True, "node_names": nodes}]}
