package se.hirt.searobots.sub.hydrogen4;

import se.hirt.searobots.api.MatchConfig;
import se.hirt.searobots.api.SubmarineController;
import se.hirt.searobots.api.VehicleConfig;
import se.hirt.searobots.engine.ControllerLoader;
import se.hirt.searobots.engine.ControllerLoader.ResolvedController;
import se.hirt.searobots.engine.SimulationListener;
import se.hirt.searobots.engine.SimulationLoop;
import se.hirt.searobots.engine.SimulationLoop.ControllerLimits;
import se.hirt.searobots.engine.SubmarineSnapshot;
import se.hirt.searobots.engine.TorpedoSnapshot;
import se.hirt.searobots.engine.WorldGenerator;

import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;

/**
 * Test-only match telemetry inspector for diagnosing Hydrogen4 behavior.
 * <p>
 * Strictly obeys clean-room observation rules: for opponent submarines, records ONLY match results,
 * physical events (positions, launches, detonations, damage), and submarine status text — never
 * opponent torpedo guidance diagnostics or target messages.
 */
public final class SparringDiagnosticsRunner {

	public static void main(String[] args) throws Exception {
		if (args.length < 2) {
			System.err.println("Usage: SparringDiagnosticsRunner <opponentAlias> <hexSeed> [swap]");
			System.exit(1);
		}
		String opponentAlias = args[0];
		long seed = Long.parseUnsignedLong(args[1].replace("0x", "").replace("0X", ""), 16);
		boolean swap = args.length >= 3 && "swap".equalsIgnoreCase(args[2]);

		ClassLoader cl = SparringDiagnosticsRunner.class.getClassLoader();
		ResolvedController h4 = ControllerLoader.resolve(Hydrogen4Submarine.class.getName(), cl);
		ResolvedController opp = ControllerLoader.resolve(opponentAlias, cl);

		int h4Id = swap ? 1 : 0;
		int oppId = swap ? 0 : 1;

		MatchConfig config = MatchConfig.withDefaults(seed).withMatchDurationTicks(120 * 60 * 50);
		var world = new WorldGenerator().generate(config);
		var sim = new SimulationLoop();
		sim.setSpeedMultiplier(1e9);
		sim.setControllerLimits(ControllerLimits.leagueDefaults());

		List<SubmarineController> ctrls = swap
				? List.of(opp.factory().get(), h4.factory().get())
				: List.of(h4.factory().get(), opp.factory().get());
		List<VehicleConfig> vehicles = swap
				? List.of(opp.vehicleConfig(), h4.vehicleConfig())
				: List.of(h4.vehicleConfig(), opp.vehicleConfig());

		Set<Integer> seenTorps = new HashSet<>();
		Map<Integer, Double> minHullDistByOwnTorp = new HashMap<>();
		int[] prevHp = {config.startingHp(), config.startingHp()};
		String[] prevStatus = {"", ""};

		sim.run(world, ctrls, vehicles, new SimulationListener() {
			@Override
			public void onTick(long tick, List<SubmarineSnapshot> subs, List<TorpedoSnapshot> torps) {
				SubmarineSnapshot sH4 = subs.get(h4Id);
				SubmarineSnapshot sOpp = subs.get(oppId);

				if (sH4.hp() != prevHp[0] || sOpp.hp() != prevHp[1]) {
					System.out.printf(Locale.ROOT,
							"[%5.1fs] DAMAGE  H4=%d(%+d)  %s=%d(%+d)%n",
							tick / 50.0, sH4.hp(), sH4.hp() - prevHp[0], opp.shortName(),
							sOpp.hp(), sOpp.hp() - prevHp[1]);
					prevHp[0] = sH4.hp();
					prevHp[1] = sOpp.hp();
				}

				String oppWord = sOpp.status().split("\\s+")[0];
				if (!sH4.status().equals(prevStatus[0]) || !oppWord.equals(prevStatus[1])) {
					System.out.printf(Locale.ROOT,
							"[%5.1fs] STATUS  H4=\"%s\" (z=%.0f, spd=%.1f) | %s=\"%s\" (z=%.0f, spd=%.1f)%n",
							tick / 50.0, sH4.status(), sH4.pose().position().z(), sH4.speed(),
							opp.shortName(), sOpp.status(), sOpp.pose().position().z(), sOpp.speed());
					prevStatus[0] = sH4.status();
					prevStatus[1] = oppWord;
				}

				for (TorpedoSnapshot t : torps) {
					if (seenTorps.add(t.id())) {
						String ownerLabel = t.ownerId() == h4Id ? "H4" : opp.shortName();
						System.out.printf(Locale.ROOT,
								"[%5.1fs] LAUNCH  torp=%d owner=%s pos=(%.0f,%.0f,%.0f) hdg=%.0fdeg%n",
								tick / 50.0, t.id(), ownerLabel,
								t.pose().position().x(), t.pose().position().y(), t.pose().position().z(),
								Math.toDegrees(t.pose().heading()));
					}
					if (t.ownerId() == h4Id) {
						double d = Hydrogen4Math.dist3D(
								t.pose().position().x(), t.pose().position().y(), t.pose().position().z(),
								sOpp.pose().position().x(), sOpp.pose().position().y(), sOpp.pose().position().z());
						minHullDistByOwnTorp.merge(t.id(), d, Math::min);
						if (!t.alive()) {
							System.out.printf(Locale.ROOT,
									"[%5.1fs] H4-TORP END id=%d det=%s minCenterDist=%.1fm phase=%s%n",
									tick / 50.0, t.id(), t.detonated(),
									minHullDistByOwnTorp.getOrDefault(t.id(), -1.0), t.diagPhase());
						}
					} else if (!t.alive()) {
						// Opponent torpedo: physical end state only (never view diag* or target*)
						System.out.printf(Locale.ROOT,
								"[%5.1fs] OPP-TORP END id=%d det=%s pos=(%.0f,%.0f,%.0f)%n",
								tick / 50.0, t.id(), t.detonated(),
								t.pose().position().x(), t.pose().position().y(), t.pose().position().z());
					}
				}

				if (tick % 1500 == 0) {
					double range = Hydrogen4Math.dist2D(
							sH4.pose().position().x(), sH4.pose().position().y(),
							sOpp.pose().position().x(), sOpp.pose().position().y());
					System.out.printf(Locale.ROOT,
							"[%5.1fs] SNAP    range=%.0fm | H4 hp=%d torps=%d z=%.0f spd=%.1f | %s hp=%d torps=%d z=%.0f spd=%.1f%n",
							tick / 50.0, range,
							sH4.hp(), sH4.torpedoesRemaining(), sH4.pose().position().z(), sH4.speed(),
							opp.shortName(), sOpp.hp(), sOpp.torpedoesRemaining(), sOpp.pose().position().z(),
							sOpp.speed());
				}
			}

			@Override
			public void onMatchEnd() {
			}
		});

		var out = sim.matchOutcome();
		var rH4 = out.controllers().get(h4Id);
		var rOpp = out.controllers().get(oppId);
		System.out.printf(Locale.ROOT,
				"OUTCOME tick=%d (%.1fs): H4 hp=%d torpsFired=%d forfeit='%s' | %s hp=%d torpsFired=%d forfeit='%s'%n",
				out.tick(), out.tick() / 50.0, rH4.hp(), rH4.torpedoesFired(), rH4.forfeitReason(),
				opp.shortName(), rOpp.hp(), rOpp.torpedoesFired(), rOpp.forfeitReason());
	}
}
