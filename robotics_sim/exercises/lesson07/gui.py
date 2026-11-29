"""Mission adapter for the same desktop lifecycle used by the earlier lessons."""

from robotics_sim.sim.escape_room import EscapeRoom, CRATE, SWITCH, DEPOSIT, HEIGHT
from .activity import arm_points


class EscapeMissionActivity:
    extra_columns = EscapeRoom.columns[4:]

    def __init__(self, world, *, duration):
        self.room = EscapeRoom(world=world, dt=world.physics.dt, duration=duration)
        self.robot = self.room.robot

    @property
    def done(self):
        return self.outcome != 'RUNNING'

    @property
    def outcome(self):
        return self.room.outcome

    @property
    def points(self):
        room = self.room
        return arm_points(room.robot.pose(), room.q, room.plant)

    @property
    def target(self):
        return (*(SWITCH if self.room.crate_moved else CRATE),HEIGHT)

    @property
    def base_goal(self):
        return self.room.request.goal if self.room.request.action=='NAVIGATE' else None

    @property
    def predictions(self):
        return ()

    @property
    def labels(self):
        return (((*(DEPOSIT if self.room.crate_moved else CRATE),.8),
                 'Crate moved' if self.room.crate_moved else 'Blocking crate'),
                ((*SWITCH,1.02),'Switch activated' if self.room.door_open else 'Switch'),
                ((3.1,3.8,.1),'EXIT open' if self.room.door_open else 'EXIT closed'))

    @property
    def readout(self):
        room=self.room
        sectors=room.components.latest_sectors
        lidar=(f'LiDAR sample: {room.sensors.time:.2f} s | '
               f'{int(room.sensors.lidar.hits.sum())}/{len(room.sensors.lidar.angles)} hits')
        if sectors is not None:
            lidar += '\nSectors [m]: '+ ' | '.join(f'{name}: {sectors[name]:.3f}' for name in ('front','left','right'))
        return (f'Mission: {room.policy.phase} | {room.outcome}\n'
                f'Crate: {"moved" if room.crate_moved else "blocking"} | Door: {"open" if room.door_open else "closed"}\n'
                f'Path: {room.path:.3f} m | Collisions: {room.collisions}\n'
                f'{lidar}\nObstacle supervisor: {room.components.supervisor.phase}\n'
                'Controller: saved Student implementations (Lessons 3-7)')

    @property
    def extra_values(self):
        return self.room.rows[-1][4:]

    def advance(self):
        self.room.step()
        return self.robot.pose()

    def stop(self):
        self.robot.set_velocity()

    def timeout(self):
        self.room.outcome='TIMEOUT'
        self.stop()
