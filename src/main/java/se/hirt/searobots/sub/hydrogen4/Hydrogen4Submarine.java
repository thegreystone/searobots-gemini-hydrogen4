package se.hirt.searobots.sub.hydrogen4;

import se.hirt.searobots.api.BattleArea;
import se.hirt.searobots.api.MatchConfig;
import se.hirt.searobots.api.MatchContext;
import se.hirt.searobots.api.MatchResult;
import se.hirt.searobots.api.Pose;
import se.hirt.searobots.api.Purpose;
import se.hirt.searobots.api.SonarTrack;
import se.hirt.searobots.api.StrategicWaypoint;
import se.hirt.searobots.api.SubmarineController;
import se.hirt.searobots.api.SubmarineInput;
import se.hirt.searobots.api.SubmarineOutput;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.ThermalLayer;
import se.hirt.searobots.api.TorpedoController;
import se.hirt.searobots.api.TorpedoLaunchCommand;
import se.hirt.searobots.api.Vec3;
import se.hirt.searobots.api.Waypoint;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Gemini Hydrogen 4 clean-room autonomous submarine controller.
 * <p>
 * Combines acoustic sprint-drift stealth, baffle-clearing weaves, thermocline depth masking,
 * cross-track bearing-only TMA with snapshot active fixes, terrain-shielded and terminal 3D
 * matador torpedo evasion, and precision tube-cleared salvo launches.
 */
public final class Hydrogen4Submarine implements SubmarineController {

	private enum TacticalState {
		OBJECTIVES, PATROL_SEARCH, TMA_TRACK, STALK_APPROACH, ATTACK_LAUNCH, BREAKAWAY, EVADE
	}

	private static final double TORPEDO_FUSE_RADIUS = 5.0;
	private static final long BASE_LAUNCH_COOLDOWN_TICKS = 550L; // 11s
	private static final long SALVO_FOLLOWUP_COOLDOWN_TICKS = 200L; // 4.0s (~92m separation, outside 50m blast radius)
	private static final long TUBE_CLEAR_HOLD_TICKS = 165L; // ~3.3s while torpedo exits tube
	private static final long BREAKAWAY_TICKS = 900L; // 18s post-shot breakaway
	private static final double MAX_ENGAGE_RANGE_M = 2950.0;
	private static final double MIN_ENGAGE_RANGE_M = 360.0;

	private MatchConfig config;
	private TerrainMap terrain;
	private BattleArea battleArea;
	private List<ThermalLayer> thermalLayers = List.of();
	private String encodedCurrents = "";
	private NavigationEngine nav;
	private TacticalTracker tracker;

	private final List<StrategicWaypoint> objectives = new ArrayList<>();
	private int objectiveIndex;

	private TacticalState state = TacticalState.PATROL_SEARCH;
	private long stateChangeTick;
	private int previousHp;
	private long lastDamageTick = -100_000L;
	private long lastLaunchTick = -100_000L;
	private long breakawayStartTick = -100_000L;
	private double breakawayHeading;
	private double breakawayDepth = -260.0;

	// Patrol & TMA leg timers
	private int patrolCycle;
	private double patrolGoalX;
	private double patrolGoalY;
	private long patrolGoalTick = -100_000L;
	private int tmaLegSign = 1;
	private long tmaLegStartTick = -100_000L;
	private long lastTacticalPingTick = -100_000L;
	private boolean pendingSnapPingLaunch;
	private long snapPingIssuedTick = -100_000L;
	private int salvoShotCount;

	// Evasion state
	private int evadeTurnSign = 1;
	private long evadeEnterTick = -100_000L;
	private long evadeLastJukeFlipTick = -100_000L;
	private long evadePhaseBLockUntilTick = -100_000L;
	private boolean evadeClearingBaffles;
	private long evadeBaffleStartTick = -100_000L;
	private long evadeBafflePingTick = -100_000L;
	private double evadeCruiseDepth = -280.0;
	private boolean evadeTerminalClimb;

	@Override
	public String name() {
		return "Gemini Hydrogen 4";
	}

	@Override
	public String shortName() {
		return "H4";
	}

	@Override
	public TorpedoController createTorpedoController() {
		return new Hydrogen4Torpedo();
	}

	@Override
	public void setObjectives(List<StrategicWaypoint> mandatoryObjectives) {
		objectives.clear();
		if (mandatoryObjectives != null) {
			objectives.addAll(mandatoryObjectives);
		}
		objectiveIndex = 0;
		if (nav != null) {
			nav.invalidateRoute();
		}
	}

	@Override
	public void onMatchStart(MatchContext context) {
		this.config = context.config();
		this.terrain = context.terrain();
		this.battleArea = config.battleArea();
		this.thermalLayers = context.thermalLayers();
		this.encodedCurrents = AcousticModel.encodeCurrents(context.currentField());
		this.nav = new NavigationEngine(context);
		this.tracker = new TacticalTracker(context);

		this.state = objectives.isEmpty() ? TacticalState.PATROL_SEARCH : TacticalState.OBJECTIVES;
		this.stateChangeTick = 0L;
		this.previousHp = config.startingHp();
		this.lastDamageTick = -100_000L;
		this.lastLaunchTick = -100_000L;
		this.breakawayStartTick = -100_000L;
		this.patrolCycle = 0;
		this.patrolGoalX = 0.0;
		this.patrolGoalY = 0.0;
		this.patrolGoalTick = -100_000L;
		this.tmaLegSign = 1;
		this.tmaLegStartTick = 0L;
		this.lastTacticalPingTick = -100_000L;
		this.pendingSnapPingLaunch = false;
		this.snapPingIssuedTick = -100_000L;
		this.salvoShotCount = 0;
		this.evadeEnterTick = -100_000L;
		this.evadeLastJukeFlipTick = -100_000L;
		this.evadePhaseBLockUntilTick = -100_000L;
		this.evadeClearingBaffles = false;
		this.evadeBaffleStartTick = -100_000L;
		this.evadeBafflePingTick = -100_000L;
	}

	@Override
	public void onMatchEnd(MatchResult result) {
		// All match state is reset in onMatchStart.
	}

	@Override
	public void onTick(SubmarineInput input, SubmarineOutput output) {
		long tick = input.tick();
		Pose pose = input.self().pose();
		Vec3 pos = pose.position();

		int hp = input.self().hp();
		if (hp < previousHp) {
			lastDamageTick = tick;
		}
		previousHp = hp;

		tracker.update(input);
		publishTrackerEstimate(output);

		TacticalState prevState = state;
		updateState(input, pos, tick);
		if (state != prevState) {
			stateChangeTick = tick;
		}

		switch (state) {
		case OBJECTIVES -> runObjectives(input, output, pos);
		case EVADE -> runEvade(input, output, pos, pose.heading(), tick);
		case BREAKAWAY -> runBreakaway(input, output, pos, tick);
		case ATTACK_LAUNCH -> runAttackLaunch(input, output, pos, pose.heading(), tick);
		case STALK_APPROACH -> runStalkApproach(input, output, pos, pose.heading(), tick);
		case TMA_TRACK -> runTmaTrack(input, output, pos, pose.heading(), tick);
		case PATROL_SEARCH -> runPatrolSearch(input, output, pos, pose.heading(), tick);
		}

		output.setStatus(buildStatusText(tick));
	}

	private void updateState(SubmarineInput input, Vec3 pos, long tick) {
		// Priority 1: Torpedo evasion or sudden damage always takes priority (except keeping objectives
		// queued after evasion ends).
		boolean recentDamage = (tick - lastDamageTick) <= 150L;
		if (tracker.hasTorpedoThreat() || recentDamage) {
			if (state != TacticalState.EVADE) {
				enterEvade(pos, tick);
			}
			return;
		}

		// Priority 2: Mandatory objectives if present
		if (objectiveIndex < objectives.size()) {
			StrategicWaypoint obj = objectives.get(objectiveIndex);
			if (Hydrogen4Math.dist2D(pos.x(), pos.y(), obj.x(), obj.y()) <= obj.arrivalRadius()) {
				objectiveIndex++;
				nav.invalidateRoute();
			}
			if (objectiveIndex < objectives.size()) {
				state = TacticalState.OBJECTIVES;
				return;
			}
		}

		// Priority 3: Post-evasion or post-launch breakaway
		if (state == TacticalState.EVADE) {
			// Clear of torpedo threat -> brief silent breakaway to re-establish awareness
			state = TacticalState.BREAKAWAY;
			breakawayStartTick = tick;
			breakawayHeading = Hydrogen4Math.normalizeAngle(input.self().pose().heading());
			breakawayDepth = chooseMaskedDepth(pos, tracker.estZ(), true);
			pendingSnapPingLaunch = false;
			return;
		}

		if (state == TacticalState.BREAKAWAY) {
			boolean tubeStillClearing = (tick - lastLaunchTick) < TUBE_CLEAR_HOLD_TICKS;
			if (tubeStillClearing) {
				return;
			}
			long minHold = tracker.estimatedEnemyHp() < 600 ? 400L : 550L;
			long fullBreak = tracker.estimatedEnemyHp() < 600 ? 600L : BREAKAWAY_TICKS;
			if (tick - breakawayStartTick < fullBreak) {
				// Allow early re-engage if we still have torpedoes, enemy is close, and cooldown elapsed
				if (tracker.hasTrack() && tracker.secondsSinceContact() < 5.0
						&& input.self().torpedoesRemaining() > 0 && tick - breakawayStartTick > minHold) {
					double d = Hydrogen4Math.dist2D(pos.x(), pos.y(), tracker.estX(), tracker.estY());
					if (d < 2450.0) {
						state = TacticalState.STALK_APPROACH;
					}
				}
				return;
			}
		}

		// Hold ATTACK_LAUNCH while waiting for snapshot ping return (up to 3 ticks)
		if (pendingSnapPingLaunch && (tick - snapPingIssuedTick) <= 3L) {
			state = TacticalState.ATTACK_LAUNCH;
			return;
		}
		if (pendingSnapPingLaunch && (tick - snapPingIssuedTick) > 3L) {
			pendingSnapPingLaunch = false;
		}

		// Priority 4: Engagement logic (hysteresis on both min and max range prevents tick oscillation)
		boolean haveTrack = tracker.hasTrack();
		boolean haveBearingOnly = !haveTrack && Double.isFinite(tracker.lastBearing())
				&& (tracker.consecutiveContactTicks() >= 2 || (tick - tracker.lastEnemyPingTick()) < 2600L);

		if (haveTrack) {
			double dist = Hydrogen4Math.dist2D(pos.x(), pos.y(), tracker.estX(), tracker.estY());
			if (state == TacticalState.ATTACK_LAUNCH && salvoShotCount == 1
					&& input.self().torpedoesRemaining() > 0 && dist <= 3100.0) {
				return; // Commit follow-up salvo shot before leaving ATTACK_LAUNCH
			}
			// Do not flood additional torpedoes at mid/long range while our previous 2-torp salvo is still mid-flight
			boolean salvoHoldWait = salvoShotCount == 0
					&& tracker.hasUnresolvedMidflightSalvo(tick, dist, tracker.estSpeed());
			double effectiveMaxRange = effectiveMaxEngageRange(pos);
			double maxExitMargin = (state == TacticalState.ATTACK_LAUNCH) ? 260.0 : -40.0;
			double minEnterRange = (state == TacticalState.ATTACK_LAUNCH) ? 310.0 : MIN_ENGAGE_RANGE_M;
			double qualityThreshold = (state == TacticalState.TMA_TRACK) ? 0.48 : 0.34;
			double uncertaintyLimit = (state == TacticalState.TMA_TRACK) ? 460.0 : 650.0;
			double activeHoldSec = (state == TacticalState.STALK_APPROACH || state == TacticalState.ATTACK_LAUNCH)
					? 45.0 : 20.0;
			boolean rangeSolid = tracker.secondsSinceActiveFix() < activeHoldSec
					|| (tracker.solutionQuality() >= qualityThreshold && tracker.uncertaintyRadius() < uncertaintyLimit);
			boolean canShoot = !salvoHoldWait && input.self().torpedoesRemaining() > 0 && dist >= minEnterRange
					&& dist <= effectiveMaxRange + maxExitMargin;

			boolean closeCrossTrackReady = dist <= 2200.0 + maxExitMargin
					&& tracker.solutionQuality() >= 0.42 && tracker.uncertaintyRadius() < 620.0
					&& tracker.recentBearingSpanDegrees() >= 7.0 && tracker.secondsSinceContact() < 5.0;
			if (canShoot && (rangeSolid || closeCrossTrackReady)) {
				if (state == TacticalState.TMA_TRACK && (tick - stateChangeTick) < 150L) {
					return;
				}
				state = TacticalState.ATTACK_LAUNCH;
			} else if (rangeSolid) {
				if ((state == TacticalState.ATTACK_LAUNCH || state == TacticalState.TMA_TRACK)
						&& (tick - stateChangeTick) < 150L) {
					return;
				}
				state = TacticalState.STALK_APPROACH;
			} else {
				if ((state == TacticalState.ATTACK_LAUNCH || state == TacticalState.STALK_APPROACH)
						&& (tick - stateChangeTick) < 150L) {
					return;
				}
				if (state != TacticalState.TMA_TRACK) {
					tmaLegStartTick = tick;
				}
				state = TacticalState.TMA_TRACK;
			}
		} else if (haveBearingOnly) {
			if (state != TacticalState.TMA_TRACK) {
				tmaLegStartTick = tick;
			}
			state = TacticalState.TMA_TRACK;
		} else {
			salvoShotCount = 0;
			state = TacticalState.PATROL_SEARCH;
		}
	}

	private double effectiveMaxEngageRange(Vec3 pos) {
		double finishBonus = tracker.estimatedEnemyHp() < 600 ? 300.0 : 0.0;
		boolean freshActive = tracker.secondsSinceActiveFix() < 15.0 || tracker.solutionQuality() >= 0.55;
		double activeBonus = freshActive ? 450.0 : 0.0;
		double spd = tracker.estSpeed();
		double hdg = tracker.estHeading();
		// Fast cruisers (>= 10.2 m/s, e.g. sprinting raiders) easily outrun >2.2km tail-chases once alerted
		if (spd >= 10.2) {
			if (Double.isFinite(hdg)) {
				double fromTargetToUs = Hydrogen4Math.bearing(tracker.estX(), tracker.estY(), pos.x(), pos.y());
				double closingCos = Math.cos(Hydrogen4Math.angleDiff(hdg, fromTargetToUs));
				if (closingCos < -0.25) {
					return 1750.0 + finishBonus * 0.5;
				}
				if (closingCos > 0.25) {
					return 2150.0 + (freshActive ? 150.0 : 0.0) + finishBonus;
				}
			}
			return 1950.0 + (freshActive ? 100.0 : 0.0) + finishBonus;
		}
		if (spd >= 8.2 && Double.isFinite(hdg)) {
			double fromTargetToUs = Hydrogen4Math.bearing(tracker.estX(), tracker.estY(), pos.x(), pos.y());
			double closingCos = Math.cos(Hydrogen4Math.angleDiff(hdg, fromTargetToUs));
			if (closingCos < -0.25) {
				return 2100.0 + activeBonus * 0.45 + finishBonus;
			}
			if (closingCos > 0.20) {
				return 3050.0 + activeBonus * 0.55 + finishBonus;
			}
		}
		if (spd >= 0.0 && spd < 7.2) {
			return MAX_ENGAGE_RANGE_M + activeBonus + finishBonus;
		}
		return 2600.0 + activeBonus * 0.65 + finishBonus;
	}

	private void enterEvade(Vec3 pos, long tick) {
		state = TacticalState.EVADE;
		evadeEnterTick = tick;
		evadeLastJukeFlipTick = tick;
		evadePhaseBLockUntilTick = -100_000L;
		evadeClearingBaffles = false;
		evadeBaffleStartTick = -100_000L;
		evadeBafflePingTick = -100_000L;
		pendingSnapPingLaunch = false;
		salvoShotCount = 0;
		nav.invalidateRoute();
		evadeTerminalClimb = pos.z() < -215.0;
		double localFloor = terrain.elevationAt(pos.x(), pos.y());
		double deepMask = Math.max(localFloor + 85.0, -275.0);
		double layerPref = chooseMaskedDepth(pos, -110.0, true);
		evadeCruiseDepth = Hydrogen4Math.clamp(Math.min(layerPref, deepMask), -295.0, -140.0);
		evadeTurnSign = tracker.threatBearingRate() >= 0.0 ? -1 : 1;
	}

	private void runObjectives(SubmarineInput input, SubmarineOutput output, Vec3 pos) {
		StrategicWaypoint obj = objectives.get(objectiveIndex);
		double speed = obj.targetSpeed() > 0 ? obj.targetSpeed() : 8.5;
		double depth = nav.clampSubDepth(obj.preferredDepth(), false);
		nav.navigateToGoal(input, output, obj.x(), obj.y(), depth, speed, false, false, 0.45, obj.purpose());
	}

	private void runPatrolSearch(
		SubmarineInput input, SubmarineOutput output, Vec3 pos, double heading, long tick) {
		// Periodic deep-water patrol waypoint selection
		double distToGoal = Hydrogen4Math.dist2D(pos.x(), pos.y(), patrolGoalX, patrolGoalY);
		if (tick - patrolGoalTick > 6500L || distToGoal < 420.0 || !nav.isSafeWater(patrolGoalX, patrolGoalY)) {
			pickPatrolGoal(pos);
			patrolGoalTick = tick;
		}

		// Alternate 9s (450 ticks) deep coast for peak hydrophone SNR and 19s fast deep quiet push
		boolean drifting = (tick % 1400L) < 450L;

		double targetDepth = chooseMaskedDepth(pos, -150.0, false);
		if (drifting) {
			// Gentle +/- 34 degree weave while coasting silently to clear stern baffles
			double baseBearing = Hydrogen4Math.bearing(pos.x(), pos.y(), patrolGoalX, patrolGoalY);
			double weaveSide = ((tick / 450L) % 2 == 0) ? 1.0 : -1.0;
			double listenBearing = Hydrogen4Math.normalizeAngle(baseBearing + weaveSide * Math.toRadians(34.0));
			output.publishStrategicWaypoint(new Waypoint(patrolGoalX, patrolGoalY, targetDepth, true), Purpose.PATROL);
			nav.steerSafeHeading(input, output, listenBearing, targetDepth, 0.0, true, false, 0.25);
		} else {
			double quietSpeed = AcousticModel.quietMaxSpeed(pos.z(), config.maxSubSpeed());
			nav.navigateToGoal(input, output, patrolGoalX, patrolGoalY, targetDepth, Math.min(quietSpeed, 10.2),
					false, false, 0.35, Purpose.PATROL);
		}

		// Ping every ~38s when totally silent, or promptly whenever enemy recently pinged/heard
		boolean urgentContact = (tick - tracker.lastEnemyPingTick()) < 500L || tracker.secondsSinceContact() < 15.0;
		boolean sparseDue = tracker.secondsSinceContact() > 30.0 && (tick - lastTacticalPingTick) > 1900L;
		if (tick > 1500L && input.activeSonarCooldownTicks() == 0 && (urgentContact || (drifting && sparseDue))
				&& tick - lastTacticalPingTick > 800L) {
			output.activeSonarPing();
			lastTacticalPingTick = tick;
		}
	}

	private void pickPatrolGoal(Vec3 pos) {
		double rIn = Math.max(1200.0, battleArea.extent() * 0.38);
		double rOut = Math.max(1800.0, battleArea.extent() * 0.64);
		double[][] sectors = {
				{rIn * 0.7, rIn * 0.4}, {-rOut * 0.7, rOut * 0.4}, {-rIn * 0.4, rIn * 0.7}, {rOut * 0.5, -rOut * 0.6},
				{0.0, 0.0}, {-rIn * 0.7, -rIn * 0.4}, {rOut * 0.6, rOut * 0.5}, {rIn * 0.4, -rIn * 0.7},
				{-rOut * 0.5, -rOut * 0.6}
		};
		// Actually cycle cleanly across all quadrants instead of re-picking the same deepest pond forever
		double bestX = Double.NaN;
		double bestY = Double.NaN;
		for (int i = 0; i < sectors.length; i++) {
			int idx = (patrolCycle + i) % sectors.length;
			double gx = sectors[idx][0];
			double gy = sectors[idx][1];
			if (nav.isSafeWater(gx, gy) && Hydrogen4Math.dist2D(pos.x(), pos.y(), gx, gy) >= 1100.0) {
				bestX = gx;
				bestY = gy;
				patrolCycle = idx + 1;
				break;
			}
		}
		if (Double.isNaN(bestX)) {
			patrolCycle++;
			bestX = 0.0;
			bestY = 0.0;
		}
		patrolGoalX = bestX;
		patrolGoalY = bestY;
		nav.invalidateRoute();
	}

	private void runTmaTrack(SubmarineInput input, SubmarineOutput output, Vec3 pos, double heading, long tick) {
		double bearing = Double.isFinite(tracker.lastBearing()) ? tracker.lastBearing()
				: Hydrogen4Math.bearing(pos.x(), pos.y(), tracker.estX(), tracker.estY());

		// Switch cross-track leg every 18s to build geometric baseline while closing briskly
		if (tick - tmaLegStartTick >= 900L) {
			tmaLegSign = -tmaLegSign;
			tmaLegStartTick = tick;
		}

		// Close briskly along bearing (28 deg after enemy ping / 40 deg passively) while staying deep and quiet
		boolean recentPing = (tick - tracker.lastEnemyPingTick()) < 2600L;
		double legDeg = recentPing ? 28.0 : 40.0;
		double legHeading = Hydrogen4Math.normalizeAngle(bearing + tmaLegSign * Math.toRadians(legDeg));
		double depth = chooseMaskedDepth(pos, tracker.estZ(), true);
		double quietSpd = Math.min(AcousticModel.quietMaxSpeed(pos.z(), config.maxSubSpeed()), 10.2);

		// Brief 2.5s listening coast at end of each leg for peak hydrophone sensitivity
		boolean miniDrift = (tick - tmaLegStartTick) > 775L;
		nav.steerSafeHeading(input, output, legHeading, depth, miniDrift ? 0.0 : quietSpd, miniDrift, false, 0.40);

		// Avoid revealing long-range active pings unless foe already pinged/strong signal or leg verification due
		boolean strongCloseSignal = Double.isFinite(tracker.lastSignalExcess()) && tracker.lastSignalExcess() >= 14.0;
		boolean enemyAlreadyNoisy = recentPing || strongCloseSignal;
		if (input.activeSonarCooldownTicks() == 0 && tick - lastTacticalPingTick > 700L
				&& ((enemyAlreadyNoisy && tick - tmaLegStartTick > 220L)
						|| tick - tmaLegStartTick > 850L || tracker.recentBearingSpanDegrees() > 9.0)) {
			output.activeSonarPing();
			lastTacticalPingTick = tick;
		}
	}

	private void runStalkApproach(SubmarineInput input, SubmarineOutput output, Vec3 pos, double heading, long tick) {
		double tx = tracker.estX();
		double ty = tracker.estY();
		double dist = Hydrogen4Math.dist2D(pos.x(), pos.y(), tx, ty);
		double bearingToTgt = Hydrogen4Math.bearing(pos.x(), pos.y(), tx, ty);

		// Keep safe standoff while our own torpedoes are actively hunting the target
		boolean ownTorpInFlight = (tick - lastLaunchTick) < 3500L;
		if (ownTorpInFlight && dist < 1050.0) {
			double orbitBrg = Hydrogen4Math.normalizeAngle(bearingToTgt + Math.PI + tmaLegSign * Math.toRadians(35.0));
			double safeDepth = chooseMaskedDepth(pos, tracker.estZ(), true);
			nav.steerSafeHeading(input, output, orbitBrg, safeDepth, 5.0, false, false, 0.35);
			return;
		}

		// Beyond 2550m close briskly on a shallow 20-deg intercept so we reach weapons range first;
		// inside 2550m angle slightly toward target's stern-flank quarter when speed/heading is known.
		double goalX = tx;
		double goalY = ty;
		if (dist <= 2550.0 && Double.isFinite(tracker.estHeading()) && tracker.estSpeed() > 2.0) {
			double sternFlank = Hydrogen4Math.normalizeAngle(tracker.estHeading() + Math.PI);
			double left = Hydrogen4Math.normalizeAngle(sternFlank - Math.toRadians(35.0));
			double right = Hydrogen4Math.normalizeAngle(sternFlank + Math.toRadians(35.0));
			double fromTgtToUs = Hydrogen4Math.bearing(tx, ty, pos.x(), pos.y());
			double chosen = Math.abs(Hydrogen4Math.angleDiff(left, fromTgtToUs)) < Math
					.abs(Hydrogen4Math.angleDiff(right, fromTgtToUs)) ? left : right;
			double standoff = Math.min(1600.0, Math.max(850.0, dist * 0.50));
			double candX = tx + Math.sin(chosen) * standoff;
			double candY = ty + Math.cos(chosen) * standoff;
			if (nav.isSafeWater(candX, candY)) {
				goalX = candX;
				goalY = candY;
			}
		} else {
			// Alternate +/- 20 deg oblique legs when closing long range; +/- 26 deg inside 4km to prevent enemy passive lock
			double legSign = ((tick / 1100L) % 2L == 0L) ? 1.0 : -1.0;
			double offDeg = dist > 4000.0 ? 18.0 : 26.0;
			double flankAngle = Hydrogen4Math.normalizeAngle(bearingToTgt + legSign * Math.toRadians(offDeg));
			double step = Math.max(500.0, dist - 2200.0);
			goalX = pos.x() + Math.sin(flankAngle) * step;
			goalY = pos.y() + Math.cos(flankAngle) * step;
		}

		// Beyond 3100m, stay strictly non-cavitating against quiet opponents so we never feed their passive TMA;
		// only exceed quietCap to catch already-damaged wrecks or fast continuously-pinging sprinters.
		boolean hideFromEnemy = dist <= 3200.0 && tracker.estimatedEnemyHp() >= 600;
		double targetDepth = chooseMaskedDepth(pos, tracker.estZ(), hideFromEnemy);
		double quietCap = AcousticModel.quietMaxSpeed(pos.z(), config.maxSubSpeed());
		boolean finishingWreck = tracker.estimatedEnemyHp() < 600;
		boolean fastLoudTarget = (tick - tracker.lastEnemyPingTick()) < 900L && tracker.estSpeed() >= 9.5;
		double speedToApproach = finishingWreck
				? Math.min(config.maxSubSpeed(), 13.0)
				: (fastLoudTarget && dist > 2600.0
						? Math.min(config.maxSubSpeed(), 11.8)
						: (dist > 3200.0 ? quietCap : Math.min(quietCap, 9.2)));
		boolean coastSilent = dist < 1900.0 && !finishingWreck && input.self().surgeSpeed() > 4.2
				&& Math.abs(Hydrogen4Math.angleDiff(heading, bearingToTgt)) < Math.toRadians(45.0)
				&& (tick % 750L) >= 560L;

		nav.navigateToGoal(input, output, goalX, goalY, targetDepth, speedToApproach, coastSilent, false, 0.45,
				Purpose.INTERCEPT);

		// Avoid alerting far targets with frequent pings beyond 3250m; refresh tightly inside weapons envelope
		boolean farRefreshDue = tick - lastTacticalPingTick > 1800L
				&& tracker.secondsSinceActiveFix() > 28.0 && tracker.uncertaintyRadius() > 450.0;
		if (input.activeSonarCooldownTicks() == 0 && tick - lastTacticalPingTick > 800L
				&& tracker.secondsSinceActiveFix() > 16.0
				&& (dist <= 3250.0 || farRefreshDue)) {
			output.activeSonarPing();
			lastTacticalPingTick = tick;
		}
	}

	private void runAttackLaunch(SubmarineInput input, SubmarineOutput output, Vec3 pos, double heading, long tick) {
		double tx = tracker.estX();
		double ty = tracker.estY();
		double tz = tracker.estZ();
		double dist = Hydrogen4Math.dist2D(pos.x(), pos.y(), tx, ty);

		// Compute target ground velocity vector
		double tvx = 0.0;
		double tvy = 0.0;
		if (Double.isFinite(tracker.estHeading()) && tracker.estSpeed() > 0.4) {
			tvx = Math.sin(tracker.estHeading()) * tracker.estSpeed();
			tvy = Math.cos(tracker.estHeading()) * tracker.estSpeed();
		}

		// Check if an island blocks direct line of fire; if so, compute detour waypoints
		List<Vec3> detours = nav.planTorpedoDetour(pos.x(), pos.y(), tx, ty, tz);
		double aimX;
		double aimY;
		double tGo = Hydrogen4Math.solveInterceptTime(tx - pos.x(), ty - pos.y(), tvx, tvy, 22.8);
		double leadX = tx + tvx * tGo;
		double leadY = ty + tvy * tGo;
		if (!detours.isEmpty()) {
			aimX = detours.getFirst().x();
			aimY = detours.getFirst().y();
		} else {
			aimX = leadX;
			aimY = leadY;
		}

		double fireBearing = Hydrogen4Math.bearing(pos.x(), pos.y(), aimX, aimY);
		double alignErr = Math.abs(Hydrogen4Math.angleDiff(heading, fireBearing));

		// Check immediate launch corridor ahead of our bow so the torpedo doesn't hit rising seabed
		double launchCorridorFloor = worstLaunchCorridorFloor(pos, heading, 260.0);
		double safeLaunchDepth = Math.max(chooseMaskedDepth(pos, tz, false), launchCorridorFloor + 34.0);
		safeLaunchDepth = nav.clampSubDepth(safeLaunchDepth, false);

		// Turn decisively (13.5 m/s when far off-bow, 8.5 m/s near alignment, 12.5 m/s near max range) to shoot first
		double maxRangeNow = effectiveMaxEngageRange(pos);
		double attackSpeed = alignErr > Math.toRadians(38.0) ? Math.min(config.maxSubSpeed(), 13.5)
				: (dist > maxRangeNow - 80.0 ? 12.5 : 8.5);
		nav.steerSafeHeading(input, output, fireBearing, safeLaunchDepth, attackSpeed, false, false,
				NavigationEngine.MAX_NO_STALL_DEFLECTION);

		output.publishFiringSolution(
				new se.hirt.searobots.api.FiringSolution(leadX, leadY, tracker.estHeading(), tracker.estSpeed(),
						tracker.solutionQuality()));

		boolean inSalvo = salvoShotCount == 1
				&& isSalvoFollowUpEligible(dist, input.self().torpedoesRemaining());
		long cooldown = inSalvo ? SALVO_FOLLOWUP_COOLDOWN_TICKS : BASE_LAUNCH_COOLDOWN_TICKS;
		boolean cooldownReady = (tick - lastLaunchTick) >= cooldown;

		// Snap-ping only if active fix is stale AND uncertainty is wide; inside 2000m with recent fix, fire without hesitating
		boolean salvoFollowUp = salvoShotCount == 1 && inSalvo;
		boolean needFreshPing = salvoFollowUp
				? (!Double.isFinite(tracker.estZ()) || tracker.secondsSinceActiveFix() > 16.0)
				: (!Double.isFinite(tracker.estZ()) || (tracker.secondsSinceActiveFix() > 13.0
						&& (tracker.uncertaintyRadius() > 210.0 || dist >= 2000.0)));
		if (needFreshPing && input.activeSonarCooldownTicks() == 0 && !pendingSnapPingLaunch
				&& alignErr < Math.toRadians(44.0) && tick - lastTacticalPingTick > 100L) {
			output.activeSonarPing();
			pendingSnapPingLaunch = true;
			snapPingIssuedTick = tick;
			lastTacticalPingTick = tick;
			return;
		}

		if (!cooldownReady || input.self().torpedoesRemaining() <= 0) {
			return;
		}
		if (dist < 320.0 || dist > maxRangeNow + (salvoFollowUp ? 450.0 : 0.0)) {
			return;
		}
		// Wait until submarine clears any rising ridge right ahead of the torpedo tube
		double minFloorMargin = (tick - stateChangeTick) > 300L ? 2.0 : 6.0;
		double minFloorAbs = (tick - stateChangeTick) > 300L ? -16.0 : -20.0;
		if (launchCorridorFloor > pos.z() - minFloorMargin || launchCorridorFloor > minFloorAbs) {
			return;
		}
		// Only block if a solid landmass/island wall (< -7m) blocks direct fire AND no detour was found
		// (allow torpedo island-avoidance override at close range if stalled > 9s)
		boolean stalledCloseOverride = (tick - stateChangeTick) > 450L && dist < 1100.0;
		if (AcousticModel.pathBlockedByShallow(terrain, pos.x(), pos.y(), tx, ty, -7.0) && detours.isEmpty()
				&& !stalledCloseOverride) {
			return;
		}

		// Require either a recent active sonar fix (or moderately recent across thermoclines),
		// a solid cross-track bearing-only solution, or a converged TMA track after 7s in ATTACK
		// so thermocline active dropouts never freeze us bow-on without firing.
		boolean hasActiveFix = Double.isFinite(tracker.estZ())
				&& (tracker.secondsSinceActiveFix() < 12.0
						|| (tracker.secondsSinceActiveFix() < 26.0 && tracker.solutionQuality() >= 0.45));
		boolean strongPassive = dist <= 2750.0 && tracker.solutionQuality() >= 0.65
				&& tracker.uncertaintyRadius() < 280.0 && tracker.recentBearingSpanDegrees() >= 8.0
				&& tracker.secondsSinceContact() < 6.0;
		boolean stalledAttackPassive = (tick - stateChangeTick) > 350L && dist <= 2850.0
				&& tracker.solutionQuality() >= 0.45 && tracker.uncertaintyRadius() < 460.0
				&& tracker.secondsSinceContact() < 9.0;
		if (!hasActiveFix && !strongPassive && !stalledAttackPassive) {
			// If active fix failed (e.g. thermocline) during 4s..7s window in ATTACK, weave obliquely to rebuild TMA
			if ((tick - stateChangeTick) > 200L) {
				double weaveDir = Hydrogen4Math.normalizeAngle(fireBearing + tmaLegSign * Math.toRadians(48.0));
				double qSpd = AcousticModel.quietMaxSpeed(pos.z(), config.maxSubSpeed());
				nav.steerSafeHeading(input, output, weaveDir, safeLaunchDepth, Math.min(qSpd, 9.5), false, false,
						0.40);
			}
			return;
		}

		// Launch cleanly aligned within 22 deg (slightly wider for close range, committed 2nd salvo, or prolonged wait)
		double maxAlignDeg = salvoFollowUp ? 32.0
				: ((dist < 900.0 || (tick - stateChangeTick) > 350L) ? 28.0 : 22.0);
		boolean snapWaitActive = pendingSnapPingLaunch && tick <= snapPingIssuedTick + 1L;
		if (alignErr <= Math.toRadians(maxAlignDeg) && !snapWaitActive) {
			pendingSnapPingLaunch = false;
			double brkLeft = Hydrogen4Math.normalizeAngle(heading - Math.toRadians(82.0));
			double brkRight = Hydrogen4Math.normalizeAngle(heading + Math.toRadians(82.0));
			double brkHeading = battleArea.distanceToBoundary(pos.x() + Math.sin(brkLeft) * 800.0,
					pos.y() + Math.cos(brkLeft) * 800.0) >= battleArea.distanceToBoundary(
							pos.x() + Math.sin(brkRight) * 800.0, pos.y() + Math.cos(brkRight) * 800.0)
									? brkLeft : brkRight;

			String mission = buildMissionData(leadX, leadY, tz, tvx, tvy, pos, heading, input.self().surgeSpeed(),
					brkHeading, tracker.secondsSinceActiveFix() > 10.0, detours);
			output.launchTorpedo(new TorpedoLaunchCommand(fireBearing, 0.0, TORPEDO_FUSE_RADIUS, mission));
			tracker.recordOwnLaunch(pos.x(), pos.y(), heading, leadX, leadY, tick);
			lastLaunchTick = tick;
			salvoShotCount++;

			// Fire a tight 2.8s 2nd salvo shot when inside 2850m (well stocked) or 2550m (4+ left / finishing crippled foe)
			boolean queueFollowUp = salvoShotCount == 1
					&& isSalvoFollowUpEligible(dist, input.self().torpedoesRemaining() - 1);
			if (!queueFollowUp) {
				salvoShotCount = 0;
				breakawayHeading = brkHeading;
				breakawayDepth = chooseMaskedDepth(pos, tz, true);
				breakawayStartTick = tick;
				state = TacticalState.BREAKAWAY;
			}
		}
	}

	private boolean isSalvoFollowUpEligible(double dist, int torpsAfterFirstShot) {
		if (torpsAfterFirstShot <= 0) {
			return false;
		}
		if (tracker.estSpeed() >= 10.5 && dist > 2100.0) {
			return false;
		}
		if (dist <= 2900.0 && torpsAfterFirstShot >= 5) {
			return true;
		}
		if (dist <= 2650.0 && torpsAfterFirstShot >= 4) {
			return true;
		}
		return dist <= 2350.0 && (torpsAfterFirstShot >= 3 || tracker.estimatedEnemyHp() < 600);
	}

	private void runBreakaway(SubmarineInput input, SubmarineOutput output, Vec3 pos, long tick) {
		if (tick - lastLaunchTick < TUBE_CLEAR_HOLD_TICKS) {
			// Keep steady while torpedo slides out of forward tube
			double holdHeading = input.self().pose().heading();
			nav.steerSafeHeading(input, output, holdHeading, pos.z(), 5.0, false, false, 0.20);
			return;
		}
		// Break perpendicular across thermocline and go silent
		boolean silentCoast = input.self().surgeSpeed() > 3.5;
		nav.steerSafeHeading(input, output, breakawayHeading, breakawayDepth, silentCoast ? 0.0 : 5.5, silentCoast,
				false, 0.42);
	}

	private void runEvade(SubmarineInput input, SubmarineOutput output, Vec3 pos, double heading, long tick) {
		double threatBrg = Double.isFinite(tracker.threatBearing()) ? tracker.threatBearing()
				: (Double.isFinite(tracker.lastBearing()) ? tracker.lastBearing()
						: Hydrogen4Math.normalizeAngle(heading + Math.PI));

		double threatDist = tracker.estimatedThreatDistance(tick);
		double injuredThreshold = input.self().hp() < 550 ? 215.0 : 155.0;
		boolean rawClose = tracker.hasConfirmedCloseThreat(tick, injuredThreshold);
		if (rawClose) {
			evadePhaseBLockUntilTick = Math.max(evadePhaseBLockUntilTick, tick + 340L);
			evadeClearingBaffles = false;
		}
		boolean confirmedClose = rawClose || tick <= evadePhaseBLockUntilTick;

		// Manage infrequent baffle clearing so Phase A maintains ~96% downwind speed while still refreshing range
		long activeAge = tick - tracker.lastThreatActiveTick();
		if (!confirmedClose) {
			if (evadeClearingBaffles) {
				boolean gotFreshFix = activeAge <= 30L && (tick - evadeBaffleStartTick) > 50L;
				boolean pingCompleted = evadeBafflePingTick >= evadeBaffleStartTick && tick >= evadeBafflePingTick + 2L;
				if (gotFreshFix || pingCompleted || activeAge >= 850L || (tick - evadeBaffleStartTick) >= 200L) {
					evadeClearingBaffles = false;
				}
			} else if ((threatDist < 950.0 && activeAge >= 500L)
					|| (activeAge >= 750L && tick - evadeEnterTick >= 1000L)) {
				evadeClearingBaffles = true;
				evadeBaffleStartTick = tick;
			}
		}

		// Defensive active ping every ~5.1s when close, stale, or right after clearing stern baffles
		boolean clearedBafflesNow = evadeClearingBaffles
				&& Math.abs(Hydrogen4Math.angleDiff(heading, threatBrg)) <= Math.toRadians(121.0);
		if (input.activeSonarCooldownTicks() == 0 && tracker.hasTorpedoThreat()
				&& (clearedBafflesNow
						|| tick - tracker.lastThreatActiveTick() > (confirmedClose || threatDist < 1300.0 ? 250L : 350L)
						|| tick - tracker.lastThreatTick() > 950L)) {
			output.activeSonarPing();
			tracker.noteDefensivePingIssued(tick);
			if (clearedBafflesNow) {
				evadeBafflePingTick = tick;
			}
		}

		// 1. Check nearby terrain cover ONLY if threat is distant and shelter lies almost straight along our escape
		if (!confirmedClose && threatDist > 850.0) {
			double[] cover = AcousticModel.findTerrainCover(terrain, battleArea, pos.x(), pos.y(), pos.z(), threatBrg,
					threatDist);
			if (cover != null && cover[2] <= -52.0) {
				double coverBrg = Hydrogen4Math.bearing(pos.x(), pos.y(), cover[0], cover[1]);
				if (Math.abs(Hydrogen4Math.angleDiff(coverBrg, threatBrg)) > Math.toRadians(145.0)) {
					nav.navigateToGoal(input, output, cover[0], cover[1], cover[2], config.maxSubSpeed(), false, true,
							NavigationEngine.MAX_NO_STALL_DEFLECTION, Purpose.EVADE);
					return;
				}
			}
		}

		// 1b. Quick snap counter-shot ONLY if already closely aligned or threat distance is actively confirmed > 1350m
		// (NEVER turn toward an unranged default-1500m threat!)
		boolean counterPassiveOk = tracker.solutionQuality() >= 0.68 && tracker.uncertaintyRadius() < 260.0
				&& tracker.recentBearingSpanDegrees() >= 9.0 && tracker.secondsSinceContact() < 5.0;
		boolean counterFixOk = (Double.isFinite(tracker.estZ())
				&& (tracker.secondsSinceActiveFix() < 18.0
						|| (tracker.secondsSinceActiveFix() < 30.0 && tracker.solutionQuality() >= 0.50)))
				|| counterPassiveOk;
		boolean confirmedFarActiveThreat = activeAge <= 250L && threatDist > 1650.0;
		double maxCounterRange = tracker.estSpeed() >= 10.5 ? 2250.0 : 3350.0;
		if (!confirmedClose && (tick - evadeEnterTick) <= 280L
				&& tracker.hasTrack() && input.self().torpedoesRemaining() >= 4
				&& (tick - lastLaunchTick) >= BASE_LAUNCH_COOLDOWN_TICKS && counterFixOk) {
			double dEnemy = Hydrogen4Math.dist2D(pos.x(), pos.y(), tracker.estX(), tracker.estY());
			double enemyBrg = Hydrogen4Math.bearing(pos.x(), pos.y(), tracker.estX(), tracker.estY());
			double enemyAlignErr = Math.abs(Hydrogen4Math.angleDiff(heading, enemyBrg));
			if (dEnemy >= 420.0 && dEnemy <= maxCounterRange) {
				double tvx = Double.isFinite(tracker.estHeading()) && tracker.estSpeed() > 0.4
						? Math.sin(tracker.estHeading()) * tracker.estSpeed() : 0.0;
				double tvy = Double.isFinite(tracker.estHeading()) && tracker.estSpeed() > 0.4
						? Math.cos(tracker.estHeading()) * tracker.estSpeed() : 0.0;
				if (enemyAlignErr <= Math.toRadians(22.0)) {
					double brkDir = Hydrogen4Math.normalizeAngle(threatBrg + Math.toRadians(165.0));
					double tgtZ = Double.isFinite(tracker.estZ()) ? tracker.estZ() : -150.0;
					String mission = buildMissionData(tracker.estX(), tracker.estY(), tgtZ, tvx, tvy, pos,
							heading, input.self().surgeSpeed(), brkDir, tracker.secondsSinceActiveFix() > 14.0,
							List.of());
					output.launchTorpedo(new TorpedoLaunchCommand(enemyBrg, 0.0, TORPEDO_FUSE_RADIUS, mission));
					tracker.recordOwnLaunch(pos.x(), pos.y(), heading, tracker.estX(), tracker.estY(), tick);
					lastLaunchTick = tick;
				} else if (confirmedFarActiveThreat && enemyAlignErr <= Math.toRadians(32.0)) {
					nav.steerSafeHeading(input, output, enemyBrg, pos.z(), 10.0, false, false,
							NavigationEngine.MAX_NO_STALL_DEFLECTION);
					return;
				}
			}
		}

		// 2. Open-water adaptive evasion:
		//    Phase A (> 390m): Maximize pure 15.0 m/s downwind velocity directly away (162 deg) to bleed 240s fuel.
		//    Phase B (confirmed <= 390m): Committed 92 deg lateral + crisp vertical terminal matador break!
		double evadeHeading;
		double evadeDepth;
		double evadeSpeed;
		boolean urgentDepth;

		if (!confirmedClose) {
			// Run fast downwind (162 deg) to bleed enemy torpedo fuel, briefly opening to 121 deg when due to clear baffles.
			double escapeDeg = evadeClearingBaffles ? 121.0 : 162.0;
			double optA = Hydrogen4Math.normalizeAngle(threatBrg + Math.toRadians(escapeDeg));
			double optB = Hydrogen4Math.normalizeAngle(threatBrg - Math.toRadians(escapeDeg));
			double scoreA = scoreEscapeDirection(pos, heading, optA) + (evadeTurnSign >= 0 ? 45.0 : -45.0);
			double scoreB = scoreEscapeDirection(pos, heading, optB) + (evadeTurnSign < 0 ? 45.0 : -45.0);
			double best = scoreA >= scoreB ? optA : optB;
			double bestScore = Math.max(scoreA, scoreB);
			double bestFloor = worstLaunchCorridorFloor(pos, best, 760.0);
			double bestBoundary = battleArea.distanceToBoundary(pos.x() + Math.sin(best) * 750.0,
					pos.y() + Math.cos(best) * 750.0);
			if (bestScore < -120.0 || bestFloor > -32.0 || bestBoundary < 450.0) {
				double[] altDegs = {132.0, -132.0, 108.0, -108.0};
				double[] altPenalties = {40.0, 40.0, 140.0, 140.0};
				for (int i = 0; i < altDegs.length; i++) {
					double cand = Hydrogen4Math.normalizeAngle(threatBrg + Math.toRadians(altDegs[i]));
					double s = scoreEscapeDirection(pos, heading, cand) - altPenalties[i];
					if (s > bestScore) {
						bestScore = s;
						best = cand;
					}
				}
			}
			evadeHeading = best;
			double localFloor = terrain.elevationAt(pos.x(), pos.y());
			double prefDepth = evadeCruiseDepth;
			if (Double.isFinite(tracker.threatDepth()) && Math.abs(prefDepth - tracker.threatDepth()) < 55.0) {
				prefDepth = tracker.threatDepth() > -145.0 ? -265.0 : -95.0;
			}
			double safeCruise = Math.max(prefDepth, localFloor + 80.0);
			evadeDepth = nav.clampSubDepth(Hydrogen4Math.clamp(safeCruise, -295.0, -110.0), false);
			double turnRemaining = Math.abs(Hydrogen4Math.angleDiff(heading, evadeHeading));
			boolean slowQuickTurn = (tick - evadeEnterTick) < 350L && input.self().surgeSpeed() < 8.5
					&& turnRemaining > Math.toRadians(100.0) && threatDist > 950.0;
			evadeSpeed = slowQuickTurn ? 7.5 : config.maxSubSpeed();
			urgentDepth = false;
		} else {
			if (tick - evadeLastJukeFlipTick >= 500L) {
				double candPos = Hydrogen4Math.normalizeAngle(threatBrg + Math.toRadians(92.0));
				double candNeg = Hydrogen4Math.normalizeAngle(threatBrg - Math.toRadians(92.0));
				double nextScore = scoreEscapeDirection(pos, heading, evadeTurnSign > 0 ? candNeg : candPos);
				double curScore = scoreEscapeDirection(pos, heading, evadeTurnSign > 0 ? candPos : candNeg);
				if (nextScore >= curScore - 160.0) {
					evadeTurnSign = -evadeTurnSign;
				}
				evadeTerminalClimb = Double.isFinite(tracker.threatDepth())
						? tracker.threatDepth() < pos.z()
						: pos.z() < -150.0;
				evadeLastJukeFlipTick = tick;
			}
			evadeHeading = Hydrogen4Math.normalizeAngle(threatBrg + evadeTurnSign * Math.toRadians(92.0));
			double floorAheadDeep = worstLaunchCorridorFloor(pos, evadeHeading, 850.0);
			double maxSafeDive = Hydrogen4Math.clamp(
					Math.max(config.ratedDepth() - 40.0, floorAheadDeep + 50.0), -345.0, -75.0);
			boolean deepRoomBelow = pos.z() > maxSafeDive + 35.0 && maxSafeDive <= -130.0;
			boolean climbUp = evadeTerminalClimb && (!deepRoomBelow || pos.z() < -140.0);
			if (climbUp) {
				evadeDepth = nav.clampSubDepth(Math.min(-65.0, Math.max(-95.0, maxSafeDive + 120.0)), false);
			} else {
				evadeDepth = maxSafeDive;
			}
			evadeSpeed = config.maxSubSpeed();
			urgentDepth = true;
		}

		nav.steerSafeHeading(input, output, evadeHeading, evadeDepth, evadeSpeed, false, urgentDepth,
				NavigationEngine.MAX_NO_STALL_DEFLECTION, threatBrg);

		// Opportunistic counter-fire (up to a 2-torp salvo) when aligned, active-locked, and not holding excess shots
		if (tracker.hasTrack() && input.self().torpedoesRemaining() >= 4 && !confirmedClose
				&& Double.isFinite(tracker.estZ())
				&& !tracker.hasUnresolvedMidflightSalvo(tick,
						Hydrogen4Math.dist2D(pos.x(), pos.y(), tracker.estX(), tracker.estY()), tracker.estSpeed())
				&& tracker.secondsSinceActiveFix() < 12.0) {
			double dEnemy = Hydrogen4Math.dist2D(pos.x(), pos.y(), tracker.estX(), tracker.estY());
			long evadeCooldown = salvoShotCount == 1
					&& isSalvoFollowUpEligible(dEnemy, input.self().torpedoesRemaining())
							? SALVO_FOLLOWUP_COOLDOWN_TICKS
							: BASE_LAUNCH_COOLDOWN_TICKS;
			double enemyBrg = Hydrogen4Math.bearing(pos.x(), pos.y(), tracker.estX(), tracker.estY());
			double maxCounterAlign = salvoShotCount == 1 ? 28.0 : 22.0;
			double maxOppCounterRange = tracker.estSpeed() >= 10.5 ? 2250.0 : 3350.0;
			if ((tick - lastLaunchTick) >= evadeCooldown && dEnemy >= 380.0 && dEnemy <= maxOppCounterRange
					&& Math.abs(Hydrogen4Math.angleDiff(heading, enemyBrg)) <= Math.toRadians(maxCounterAlign)
					&& worstLaunchCorridorFloor(pos, enemyBrg, 240.0) <= Math.min(pos.z() - 4.0, -16.0)
					&& !AcousticModel.pathBlockedByShallow(terrain, pos.x(), pos.y(), tracker.estX(), tracker.estY(),
							-8.0)) {
				double tvx = Double.isFinite(tracker.estHeading()) && tracker.estSpeed() > 0.4
						? Math.sin(tracker.estHeading()) * tracker.estSpeed() : 0.0;
				double tvy = Double.isFinite(tracker.estHeading()) && tracker.estSpeed() > 0.4
						? Math.cos(tracker.estHeading()) * tracker.estSpeed() : 0.0;
				String mission = buildMissionData(tracker.estX(), tracker.estY(), tracker.estZ(), tvx, tvy, pos,
						heading, input.self().surgeSpeed(), evadeHeading, false, List.of());
				output.launchTorpedo(new TorpedoLaunchCommand(enemyBrg, 0.0, TORPEDO_FUSE_RADIUS, mission));
				tracker.recordOwnLaunch(pos.x(), pos.y(), heading, tracker.estX(), tracker.estY(), tick);
				lastLaunchTick = tick;
				salvoShotCount = salvoShotCount == 1 ? 0 : 1;
			}
		}
	}

	private double worstLaunchCorridorFloor(Vec3 pos, double heading, double maxDist) {
		double worst = terrain.elevationAt(pos.x(), pos.y());
		double sinH = Math.sin(heading);
		double cosH = Math.cos(heading);
		for (double d = 35.0; d <= maxDist; d += 30.0) {
			double f = terrain.elevationAt(pos.x() + sinH * d, pos.y() + cosH * d);
			if (f > worst) {
				worst = f;
			}
		}
		return worst;
	}

	private double scoreEscapeDirection(Vec3 pos, double currentHeading, double candidate) {
		double sinC = Math.sin(candidate);
		double cosC = Math.cos(candidate);
		double boundaryNear = battleArea.distanceToBoundary(pos.x() + sinC * 750.0, pos.y() + cosC * 750.0);
		double worstFloor = worstLaunchCorridorFloor(pos, candidate, 760.0);
		double align = Math.cos(Hydrogen4Math.angleDiff(candidate, currentHeading));
		double penaltyBoundary = boundaryNear < 480.0 ? (480.0 - boundaryNear) * 2.4 : 0.0;
		double penaltyShallow = worstFloor > -32.0 ? (worstFloor + 32.0) * 85.0 : 0.0;
		return boundaryNear * 0.25 - penaltyBoundary - penaltyShallow + align * 50.0;
	}

	private double chooseMaskedDepth(Vec3 pos, double enemyZ, boolean hide) {
		double localFloor = terrain.elevationAt(pos.x(), pos.y());
		return AcousticModel.chooseTacticalDepth(localFloor, enemyZ, hide, thermalLayers, 42.0, config.ratedDepth());
	}

	private String buildMissionData(
		double tx, double ty, double tz, double tvx, double tvy, Vec3 ownPos, double ownHeading, double ownSpeed,
		double breakHeading, boolean needEarlyPing, List<Vec3> detours) {
		var detourSb = new StringBuilder();
		for (Vec3 wp : detours) {
			if (!detourSb.isEmpty()) {
				detourSb.append(';');
			}
			detourSb.append(String.format(Locale.ROOT, "%.1f,%.1f,%.1f", wp.x(), wp.y(), wp.z()));
		}
		return String.format(Locale.ROOT,
				"%.1f|%.1f|%.1f|%.2f|%.2f|%.1f|%.1f|%.4f|%.2f|%.4f|%s|%s|%s",
				tx, ty, tz, tvx, tvy, ownPos.x(), ownPos.y(), ownHeading, ownSpeed, breakHeading,
				needEarlyPing ? "1" : "0", detourSb.toString(), encodedCurrents);
	}

	private void publishTrackerEstimate(SubmarineOutput output) {
		SonarTrack.Estimate est = tracker.currentEstimate();
		if (est != null) {
			double alive = Math.max(0.05, 1.0 - est.secondsSinceContact() / 70.0);
			output.publishContactEstimate(est.toContactEstimate(alive, "H4-tgt"));
		}
	}

	private String buildStatusText(long tick) {
		return switch (state) {
		case OBJECTIVES -> "OBJ";
		case PATROL_SEARCH -> (tick % 1400L < 450L) ? "DRIFT" : "PATROL";
		case TMA_TRACK -> "TMA";
		case STALK_APPROACH -> "STALK";
		case ATTACK_LAUNCH -> "ATTACK";
		case BREAKAWAY -> "BREAK";
		case EVADE -> "EVADE";
		};
	}
}
