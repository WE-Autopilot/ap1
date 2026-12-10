"""
Connecting to a CARLA server and putting it in synchronous mode. Only
record_bag.py talks to CARLA; filter_bag.py works on bag files alone.
"""


def versions_match(client_version, server_version):
    """Compare releases only: a source-built server reports e.g. 0.9.16-12-gabc123."""
    return client_version.split('-')[0] == server_version.split('-')[0]


def connect(host, port):
    """A carla.Client for a server of the same version; exits with a clear message if not."""
    import carla
    client = carla.Client(host, port)
    client.set_timeout(10.0)
    try:
        server = client.get_server_version()
    except RuntimeError as e:
        raise SystemExit(f'can\'t reach a CARLA server at {host}:{port} ({e}). Is it running? '
                         'See "Recording a raw bag" in simulation/recorder/README.md') from None
    local = client.get_client_version()
    if not versions_match(local, server):
        raise SystemExit(
            f'CARLA client {local} doesn\'t match the server at {host}:{port}, which is {server}. '
            f'Install the matching client: python3 -m pip install carla=={server.split("-")[0]} '
            '--break-system-packages')
    return client


def open_world(client, map_name, tick_s):
    """
    The world on map_name in synchronous mode at tick_s. Returns (world, settings
    to restore when done, which are asynchronous so the server keeps running).
    """
    import carla
    client.set_timeout(60.0)    # loading a map is slow
    world = client.get_world()
    original = world.get_settings()
    original.synchronous_mode = False   # left in sync mode, the server would freeze
    world.apply_settings(original)
    # CARLA 1.0 ships only the layered Town01_Opt etc., so Town01 means that there
    maps = {m.rsplit('/', 1)[-1].lower() for m in client.get_available_maps()}
    if map_name.lower() not in maps and f'{map_name}_opt'.lower() in maps:
        map_name += '_Opt'
    if world.get_map().name.rsplit('/', 1)[-1].lower() != map_name.lower():
        world = client.load_world(map_name)
    else:
        # Reloading the map it's already on can wedge the server, so keep it and just
        # remove what an earlier run left behind (a killed run never cleans up).
        cars = [c for c in world.get_actors().filter('vehicle.*')
                if c.attributes.get('role_name') == 'hero']
        stale = cars + [s for s in world.get_actors().filter('sensor.*')
                        if s.parent is not None and s.parent.id in {c.id for c in cars}]
        client.apply_batch([carla.command.DestroyActor(a.id) for a in stale])
    client.set_timeout(10.0)   # from here a stalled server fails in 10 s, not 60
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = tick_s
    world.apply_settings(settings)
    return world, original
