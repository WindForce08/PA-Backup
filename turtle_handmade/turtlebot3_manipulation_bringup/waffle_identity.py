"""Shared identity rules for the four physical Waffles in lesson 19."""

DOMAINS = {f'waffle{i}': 66 + i for i in range(1, 5)}
RMF_DOMAIN = 33


def publisher_name(name):
    return f'{name}_state_publisher'


def check_publisher(name, publishers):
    # Inspect the real /robot_description writers, not a second marker node.
    found = [p.node_name for p in publishers]
    if found != [publisher_name(name)]:
        raise RuntimeError(
            f'expected one /robot_description from {publisher_name(name)}, got {found}. '
            'Check Pi identity, domain and duplicate bringups.')


def robot_argument():
    from launch.actions import DeclareLaunchArgument
    return DeclareLaunchArgument(
        'robot_name', default_value='', choices=['', *DOMAINS],
        description='Physical Waffle name (defaults to WAFFLE_NAME). Leave both unset for standalone use.')


def configure_robot(context):
    """Apply before launching any ROS processes. Leave unnamed setups alone."""
    from launch.actions import LogInfo, SetEnvironmentVariable
    from launch.substitutions import LaunchConfiguration

    env_name = context.environment.get('WAFFLE_NAME', '')
    argument = LaunchConfiguration('robot_name').perform(context)
    if argument and env_name and argument != env_name:
        raise ValueError(f'robot_name={argument} conflicts with WAFFLE_NAME={env_name}')
    name = argument or env_name
    if not name:
        return '', []
    if name not in DOMAINS:
        raise ValueError('WAFFLE_NAME must be waffle1, waffle2, waffle3 or waffle4')
    domain = str(DOMAINS[name])
    current = context.environment.get('ROS_DOMAIN_ID')
    if current and current != domain:
        raise ValueError(f'{name} needs domain {domain}, got {current}. '
                         f'Run source ~/waffle_mpx/src/tools/waffle_env.bash {name}')
    return name, [
        SetEnvironmentVariable('WAFFLE_NAME', name),
        SetEnvironmentVariable('ROS_DOMAIN_ID', domain),
        LogInfo(msg=f'[Waffle] {name}  ROS_DOMAIN_ID={domain}'),
    ]
