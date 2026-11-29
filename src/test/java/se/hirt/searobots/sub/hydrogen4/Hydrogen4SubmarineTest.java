package se.hirt.searobots.sub.hydrogen4;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import se.hirt.searobots.api.MatchConfig;
import se.hirt.searobots.api.MovementPattern;
import se.hirt.searobots.api.NoisePolicy;
import se.hirt.searobots.api.Purpose;
import se.hirt.searobots.api.StrategicWaypoint;
import se.hirt.searobots.api.SubmarineController;
import se.hirt.searobots.api.VehicleConfig;
import se.hirt.searobots.engine.SimulationListener;
import se.hirt.searobots.engine.SimulationLoop;
import se.hirt.searobots.engine.SimulationLoop.ControllerLimits;
import se.hirt.searobots.engine.SimulationListeners;
import se.hirt.searobots.engine.SubmarineSnapshot;
import se.hirt.searobots.engine.TorpedoSnapshot;
import se.hirt.searobots.engine.WorldGenerator;
import se.hirt.searobots.engine.replay.ReplayWriter;
import se.hirt.searobots.engine.ships.DefaultAttackSub;

import javax.tools.JavaCompiler;
import javax.tools.ToolProvider;
import java.io.ByteArrayOutputStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;

class Hydrogen4SubmarineTest {

	@Test
	void compilesStandaloneWithOnlySeaRobotsApi() throws Exception {
		JavaCompiler compiler = ToolProvider.getSystemJavaCompiler();
		assertTrue(compiler != null, "Tests must run on a JDK (not a JRE)");

		Path apiLocation = Path
				.of(SubmarineController.class.getProtectionDomain().getCodeSource().getLocation().toURI());
		Path sourceRoot = Path.of("src", "main", "java");
		List<String> sources;
		try (var stream = Files.walk(sourceRoot)) {
			sources = stream.filter(p -> p.toString().endsWith(".java")).map(Path::toString).toList();
		}
		assertFalse(sources.isEmpty(), "Expected Java sources under src/main/java");

		Path outDir = Files.createTempDirectory("searobots-h4-javac-check");
		var args = new ArrayList<String>();
		args.add("--release");
		args.add("25");
		args.add("-proc:none");
		args.add("-cp");
		args.add(apiLocation.toString());
		args.add("-d");
		args.add(outDir.toString());
		args.addAll(sources);

		var err = new ByteArrayOutputStream();
		int exitCode = compiler.run(null, null, err, args.toArray(String[]::new));
		assertEquals(0, exitCode,
				"Standalone javac against searobots-api only failed:\n" + err.toString(StandardCharsets.UTF_8));
	}

	@Test
	void survivesSoloPatrolAcrossSeedsUnderLeagueLimits() {
		long[] seeds = {0x2cL, 0x13L, 0x202612L};
		for (long seed : seeds) {
			var config = MatchConfig.withDefaults(seed).withMatchDurationTicks(5 * 60 * 50);
			var world = new WorldGenerator().generate(config);

			var sim = new SimulationLoop();
			sim.setSpeedMultiplier(1e9);
			sim.setControllerLimits(ControllerLimits.leagueDefaults());

			var survived = new AtomicBoolean(true);
			var finalHp = new AtomicInteger();

			sim.run(world, List.of(new Hydrogen4Submarine()), List.of(VehicleConfig.submarine()),
					new SimulationListener() {
						@Override
						public void onTick(long tick, List<SubmarineSnapshot> subs, List<TorpedoSnapshot> torps) {
							var self = subs.getFirst();
							finalHp.set(self.hp());
							if (self.hp() < config.startingHp() || self.forfeited()) {
								survived.set(false);
								sim.stop();
							}
						}

						@Override
						public void onMatchEnd() {
						}
					});

			assertEquals("", sim.forfeitReason(0), "Controller must not violate league guardrails on seed " + seed);
			assertTrue(survived.get(),
					"Hydrogen4Submarine took damage or forfeited on solo patrol seed=" + seed + " hp=" + finalHp.get());
		}
	}

	@Test
	void completesMandatoryObjectivesSafely() {
		long seed = 0x2cL;
		var config = MatchConfig.withDefaults(seed).withMatchDurationTicks(12 * 60 * 50);
		var world = new WorldGenerator().generate(config);
		var spawn = world.spawnPoints().getFirst();
		double safeHeading = WorldGenerator.findSafeHeading(world.terrain(), spawn.x(), spawn.y());
		double heading = Double.isNaN(safeHeading) ? Math.atan2(-spawn.x(), -spawn.y()) : safeHeading;
		double goalX = spawn.x() + Math.sin(heading) * 1600.0;
		double goalY = spawn.y() + Math.cos(heading) * 1600.0;
		if (world.terrain().elevationAt(goalX, goalY) > -80.0) {
			goalX = 0.0;
			goalY = 0.0;
		}
		final double fx = goalX;
		final double fy = goalY;

		var sub = new Hydrogen4Submarine();
		sub.setObjectives(List.of(new StrategicWaypoint(fx, fy, -140.0, Purpose.PATROL, NoisePolicy.NORMAL,
				MovementPattern.DIRECT, 280.0, 9.0)));

		var sim = new SimulationLoop();
		sim.setSpeedMultiplier(1e9);
		sim.setControllerLimits(ControllerLimits.leagueDefaults());

		var reached = new AtomicBoolean(false);
		sim.run(world, List.of(sub), List.of(VehicleConfig.submarine()), new SimulationListener() {
			@Override
			public void onTick(long tick, List<SubmarineSnapshot> subs, List<TorpedoSnapshot> torps) {
				var self = subs.getFirst();
				var pos = self.pose().position();
				if (Math.hypot(pos.x() - fx, pos.y() - fy) < 300.0) {
					reached.set(true);
					sim.stop();
				}
			}

			@Override
			public void onMatchEnd() {
			}
		});

		assertEquals("", sim.forfeitReason(0));
		assertTrue(reached.get(), "Expected submarine to reach mandatory objective");
	}

	@Test
	void runsCombatMatchAgainstDefaultAndRecordsReplay() throws Exception {
		long seed = 0x13L;
		var config = MatchConfig.withDefaults(seed).withMatchDurationTicks(20 * 60 * 50);
		var world = new WorldGenerator().generate(config);

		var sim = new SimulationLoop();
		sim.setSpeedMultiplier(1e9);
		sim.setControllerLimits(ControllerLimits.leagueDefaults());
		sim.setTicksAfterDecision(10 * 50);

		String replaysDir = System.getProperty("searobots.replaysDir", "target/replays");
		Path replayPath = Path.of(replaysDir, "hydrogen4-vs-default.srl");
		var frames = new AtomicInteger();
		var counter = new SimulationListener() {
			@Override
			public void onTick(long tick, List<SubmarineSnapshot> subs, List<TorpedoSnapshot> torps) {
				frames.incrementAndGet();
			}

			@Override
			public void onMatchEnd() {
			}
		};

		try (var writer = new ReplayWriter(config, world.spawnPoints(), replayPath)) {
			sim.run(world, List.of(new Hydrogen4Submarine(), new DefaultAttackSub()),
					List.of(VehicleConfig.submarine(), VehicleConfig.submarine()),
					SimulationListeners.composite(counter, writer));
		}

		assertEquals("", sim.forfeitReason(0), "Hydrogen4Submarine must not violate league guardrails");
		assertTrue(frames.get() > 100, "Expected simulation to run");
		assertTrue(Files.isRegularFile(replayPath) && Files.size(replayPath) > 0,
				"Expected replay written to " + replayPath);
	}
}
