package se.hirt.searobots.sub.hydrogen4;

import se.hirt.searobots.api.BattleArea;
import se.hirt.searobots.api.CurrentField;
import se.hirt.searobots.api.MatchConfig;
import se.hirt.searobots.api.MatchContext;
import se.hirt.searobots.api.PathPlanner;
import se.hirt.searobots.api.Pose;
import se.hirt.searobots.api.Purpose;
import se.hirt.searobots.api.SubmarineInput;
import se.hirt.searobots.api.SubmarineOutput;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.Vec2;
import se.hirt.searobots.api.Vec3;
import se.hirt.searobots.api.Velocity;
import se.hirt.searobots.api.Waypoint;

import java.util.List;

/**
 * Clean-room 3D navigation, A* routing, terrain/boundary safety shield, and non-stalling
 * rate-damped submarine autopilot.
 */
final class NavigationEngine {

	// Maximum surface deflection before SubmarinePhysics lift stall (25 deg / 45 deg = 0.5556)
	static final double MAX_NO_STALL_DEFLECTION = 25.0 / 45.0;
	private static final double MIN_SURFACE_DEPTH = -24.0;
	private static final double NORMAL_FLOOR_CLEARANCE = 38.0;
	private static final double SOFT_BOUNDARY_MARGIN = 760.0;
	private static final double HARD_BOUNDARY_MARGIN = 360.0;
	private static final double WAYPOINT_ARRIVAL_M = 220.0;

	private final MatchConfig config;
	private final TerrainMap terrain;
	private final BattleArea battleArea;
	private final CurrentField currentField;
	private final PathPlanner subPlanner;
	private final PathPlanner shallowFallbackPlanner;
	private final PathPlanner torpedoPlanner;

	private List<Vec3> activeRoute = List.of();
	private int routeIndex;
	private double plannedGoalX = Double.NaN;
	private double plannedGoalY = Double.NaN;
	private long lastPlanTick = -1000;
	private int avoidTurnLockSign;
	private long avoidTurnLockUntilTick = -1000;

	NavigationEngine(MatchContext context) {
		this.config = context.config();
		this.terrain = context.terrain();
		this.battleArea = config.battleArea();
		this.currentField = context.currentField();
		this.subPlanner = new PathPlanner(terrain, -75.0, 220.0, 85.0, 350.0, 4.0);
		this.shallowFallbackPlanner = new PathPlanner(terrain, -42.0, 130.0, 85.0, 260.0, 3.0);
		this.torpedoPlanner = new PathPlanner(terrain, -15.0, 55.0, 75.0, 95.0, 2.0);
	}

	boolean isSafeWater(double x, double y) {
		return battleArea.contains(x, y) && subPlanner.isSafe(x, y);
	}

	void invalidateRoute() {
		activeRoute = List.of();
		routeIndex = 0;
	}

	/**
	 * Plans and follows an A* route to {@code (goalX, goalY, goalZ)}, publishing waypoints and
	 * steering via the safety-shielded autopilot.
	 */
	void navigateToGoal(
		SubmarineInput input, SubmarineOutput output, double goalX, double goalY, double goalZ,
		double desiredSpeed, boolean silentCoast, boolean urgentDepth, double maxRudderLimit, Purpose purpose) {
		Pose pose = input.self().pose();
		Vec3 pos = pose.position();
		long tick = input.tick();

		boolean goalShifted = Double.isNaN(plannedGoalX)
				|| Hydrogen4Math.dist2D(goalX, goalY, plannedGoalX, plannedGoalY) > 280.0;
		while (routeIndex < activeRoute.size()) {
			Vec3 wp = activeRoute.get(routeIndex);
			if (Hydrogen4Math.dist2D(pos.x(), pos.y(), wp.x(), wp.y()) < WAYPOINT_ARRIVAL_M) {
				routeIndex++;
			} else {
				break;
			}
		}

		if (activeRoute.isEmpty() || routeIndex >= activeRoute.size()
				|| (goalShifted && tick - lastPlanTick >= 75)) {
			double safeGoalZ = clampSubDepth(goalZ, urgentDepth);
			List<Vec3> planned = subPlanner.findPath(pos.x(), pos.y(), goalX, goalY, safeGoalZ, 0.22, 240.0);
			if (planned.isEmpty()) {
				planned = shallowFallbackPlanner.findPath(pos.x(), pos.y(), goalX, goalY, safeGoalZ, 0.22, 240.0);
			}
			if (planned.isEmpty()) {
				planned = List.of(new Vec3(goalX, goalY, safeGoalZ));
			}
			activeRoute = planned;
			routeIndex = 0;
			// Skip initial grid snap waypoint if already right on top of it
			while (routeIndex < activeRoute.size() - 1
					&& Hydrogen4Math.dist2D(pos.x(), pos.y(), activeRoute.get(routeIndex).x(),
							activeRoute.get(routeIndex).y()) < WAYPOINT_ARRIVAL_M * 0.7) {
				routeIndex++;
			}
			plannedGoalX = goalX;
			plannedGoalY = goalY;
			lastPlanTick = tick;
		}

		for (int i = routeIndex; i < activeRoute.size(); i++) {
			Vec3 wp = activeRoute.get(i);
			output.publishWaypoint(new Waypoint(wp.x(), wp.y(), wp.z(), i == routeIndex));
		}
		output.publishStrategicWaypoint(new Waypoint(goalX, goalY, goalZ, true), purpose);

		Vec3 currentWp = activeRoute.get(Math.min(routeIndex, activeRoute.size() - 1));
		double desiredHeading = Hydrogen4Math.bearing(pos.x(), pos.y(), currentWp.x(), currentWp.y());
		// Respect tactical deep depth whenever local terrain allows rather than staying pinned to route ceiling
		double localSafe = terrain.elevationAt(pos.x(), pos.y()) + 55.0;
		double wpDepth = localSafe > goalZ ? Math.max(goalZ, currentWp.z()) : goalZ;
		steerSafeHeading(input, output, desiredHeading, wpDepth, desiredSpeed, silentCoast, urgentDepth, maxRudderLimit);
	}

	/**
	 * Steers toward an immediate heading/depth/speed with full boundary, island, and floor guards.
	 */
	void steerSafeHeading(
		SubmarineInput input, SubmarineOutput output, double desiredHeading, double desiredDepth,
		double desiredSpeed, boolean silentCoast, boolean urgentDepth, double maxRudderLimit) {
		steerSafeHeading(input, output, desiredHeading, desiredDepth, desiredSpeed, silentCoast, urgentDepth,
				maxRudderLimit, Double.NaN);
	}

	void steerSafeHeading(
		SubmarineInput input, SubmarineOutput output, double desiredHeading, double desiredDepth,
		double desiredSpeed, boolean silentCoast, boolean urgentDepth, double maxRudderLimit,
		double threatAvoidHeading) {
		Pose pose = input.self().pose();
		Vec3 pos = pose.position();
		Velocity vel = input.self().velocity();
		double currentSpeed = input.self().surgeSpeed();

		double distBoundary = battleArea.distanceToBoundary(pos.x(), pos.y());
		boolean highSpeedEvade = urgentDepth || desiredSpeed >= 13.0;
		double safeHeading = applyBoundarySafety(pos, desiredHeading, highSpeedEvade, threatAvoidHeading);
		safeHeading = applyHorizontalObstacleAvoidance(pos, pose.heading(), currentSpeed, desiredDepth, highSpeedEvade,
				safeHeading, threatAvoidHeading, input.tick());
		// Boundary guard runs AFTER obstacle avoidance too so terrain repulsion can never push us out of bounds
		if (distBoundary < SOFT_BOUNDARY_MARGIN) {
			safeHeading = applyBoundarySafety(pos, safeHeading, highSpeedEvade, threatAvoidHeading);
		}

		double sinkRate = Math.max(0.0, -vel.linear().z());
		double bowPitchDrop = pose.pitch() < 0.0 ? Math.sin(-pose.pitch()) * 38.0 : 0.0;
		double shallowSpeedExtra = (pos.z() > -120.0 && Math.abs(currentSpeed) > 10.0) ? 16.0 : 0.0;
		double clearance = Math.max(NORMAL_FLOOR_CLEARANCE, input.recommendedTerrainClearance() + 22.0)
				+ sinkRate * 8.5 + bowPitchDrop + shallowSpeedExtra;
		double safeDepth = applyTerrainDepthSafety(pos, pose.heading(), safeHeading, currentSpeed, sinkRate,
				bowPitchDrop, desiredDepth, clearance, urgentDepth, input.self().hp() < 550);

		// Emergency terrain clearance / brake on immediate rock collision, cliff wall, or steep dive into ridge
		double localFloor = terrain.elevationAt(pos.x(), pos.y());
		double halfBeam = Math.abs(currentSpeed) > 10.5 ? 36.0 : 30.0;
		double floorClose = worstFloorCorridor(pos.x(), pos.y(), pose.heading(), 16.0, 130.0, 12.0, halfBeam);
		double floorCliff = worstFloorCorridor(pos.x(), pos.y(), pose.heading(), 16.0, highSpeedEvade ? 190.0 : 130.0,
				12.0, halfBeam);
		double floorImmediate = worstFloorCorridor(pos.x(), pos.y(), pose.heading(), 16.0, 270.0, 14.0, halfBeam);
		double floorDiveAhead = worstFloorCorridor(pos.x(), pos.y(), pose.heading(), 24.0, 440.0, 18.0, halfBeam);
		double effectiveZ = pos.z() - bowPitchDrop;
		boolean groundedOrVeryShallow = localFloor > -26.0 || pos.z() > -18.0;
		boolean divingIntoRidge = (vel.linear().z() < -0.9 || pose.pitch() < -0.06)
				&& floorDiveAhead > effectiveZ - (34.0 + sinkRate * 8.5);
		boolean cliffClose = floorCliff > -28.0;
		boolean cliffWallAhead = floorImmediate > -26.0;
		boolean imminentRock = floorImmediate > effectiveZ - 14.0 || cliffWallAhead;
		double targetSpeed = desiredSpeed;
		boolean clutch = !silentCoast;
		if (imminentRock || divingIntoRidge) {
			double criticalFloor = divingIntoRidge ? Math.max(floorImmediate, floorDiveAhead) : floorImmediate;
			safeDepth = clampSubDepth(Math.max(safeDepth, criticalFloor + 46.0 + sinkRate * 5.5 + bowPitchDrop), true);
			urgentDepth = true;
			if (!highSpeedEvade && currentSpeed > 4.0
					&& (floorClose > effectiveZ + 12.0 || (cliffWallAhead && pos.z() > -85.0 && currentSpeed > 6.5))) {
				clutch = true;
				targetSpeed = (localFloor > -26.0 && currentSpeed < 5.5) ? 4.2 : -1.8; // arrest non-evade cliff impact
			} else if (highSpeedEvade && currentSpeed > 5.0
					&& (localFloor > pos.z() - 10.0 || floorClose > effectiveZ + 8.0 || (cliffClose && pos.z() > -56.0))) {
				clutch = true;
				targetSpeed = -1.8; // brake ONLY on <130m impending rock collision or <190m surfaced island cliff
			} else if (!highSpeedEvade && cliffWallAhead && currentSpeed > 5.0) {
				targetSpeed = Math.min(targetSpeed, 5.0);
			} else if (groundedOrVeryShallow && currentSpeed < 4.5) {
				clutch = true;
				targetSpeed = Math.min(Math.max(desiredSpeed, 5.2), 6.2);
			} else if (!highSpeedEvade && floorImmediate > effectiveZ - 14.0 && currentSpeed > 8.5) {
				targetSpeed = Math.min(targetSpeed, 8.5);
			}
		} else if (!highSpeedEvade && !urgentDepth && desiredSpeed <= 11.5 && safeDepth > pos.z() + 40.0
				&& currentSpeed > 9.0) {
			targetSpeed = Math.min(targetSpeed, 9.0);
		}

		// Strong boundary defense (tangent-slide along walls during EVADE; slow only when pointing nearly straight out of bounds)
		double toCenter = Hydrogen4Math.bearing(pos.x(), pos.y(), 0.0, 0.0);
		double centerCos = Math.cos(Hydrogen4Math.angleDiff(pose.heading(), toCenter));
		if (distBoundary < HARD_BOUNDARY_MARGIN && centerCos < 0.05) {
			if (distBoundary < 230.0 && currentSpeed > 2.5 && centerCos < -0.15) {
				clutch = true;
				targetSpeed = -1.5;
			} else {
				targetSpeed = Math.min(targetSpeed, distBoundary < 280.0 ? 5.2 : 8.5);
			}
		}

		// Override low drift/patrol rudder caps whenever hazard avoidance or boundary defense is actively turning us
		boolean safetyTurnActive = imminentRock || divingIntoRidge || distBoundary < SOFT_BOUNDARY_MARGIN
				|| Math.abs(Hydrogen4Math.angleDiff(desiredHeading, safeHeading)) > Math.toRadians(12.0);
		double effectiveRudderLimit = safetyTurnActive ? MAX_NO_STALL_DEFLECTION : maxRudderLimit;

		// Crab heading for ocean current only when moving with meaningful speed
		double waterSpeed = Math.max(Math.abs(currentSpeed), clutch ? Math.max(0.0, targetSpeed) : 0.0);
		double steerHeading = safeHeading;
		if (waterSpeed >= 2.0 && targetSpeed >= 0.0) {
			Vec2 cur = currentField.currentAt(pos.z());
			steerHeading = Hydrogen4Math.compensateCurrentHeading(safeHeading, waterSpeed, cur.x(), cur.y());
		}

		applyActuators(pose, vel, currentSpeed, steerHeading, safeDepth, targetSpeed, clutch, urgentDepth,
				effectiveRudderLimit, output);
	}

	/**
	 * Computes up to 2 intermediate island-avoiding waypoints for a torpedo if the direct path crosses
	 * very shallow islands ({@code floor > -12 m}). Returns empty list if the direct path is clear
	 * or if A* routes directly.
	 */
	List<Vec3> planTorpedoDetour(double startX, double startY, double targetX, double targetY, double depthZ) {
		if (!AcousticModel.pathBlockedByShallow(terrain, startX, startY, targetX, targetY, -12.0)) {
			return List.of();
		}
		List<Vec3> raw = torpedoPlanner.findPath(startX, startY, targetX, targetY, Math.min(depthZ, -35.0), 0.35, 160.0);
		if (raw.size() <= 2) {
			return List.of();
		}
		if (raw.size() <= 4) {
			return raw.subList(1, raw.size() - 1);
		}
		int mid1 = raw.size() / 3;
		int mid2 = (2 * raw.size()) / 3;
		return List.of(raw.get(mid1), raw.get(mid2));
	}

	double clampSubDepth(double depth, boolean allowOverPressure) {
		double floorMarginLimit = allowOverPressure ? config.ratedDepth() - 45.0 : config.ratedDepth() + 12.0;
		double deepestAllowed = Math.max(config.crushDepth() + 160.0, floorMarginLimit);
		return Hydrogen4Math.clamp(depth, deepestAllowed, MIN_SURFACE_DEPTH);
	}

	private double applyBoundarySafety(
		Vec3 pos, double desiredHeading, boolean highSpeedEvade, double threatAvoidHeading) {
		double distBoundary = battleArea.distanceToBoundary(pos.x(), pos.y());
		if (distBoundary >= SOFT_BOUNDARY_MARGIN) {
			return desiredHeading;
		}
		double toCenter = Hydrogen4Math.bearing(pos.x(), pos.y(), 0.0, 0.0);
		if (highSpeedEvade && distBoundary > HARD_BOUNDARY_MARGIN * 0.65) {
			// During torpedo evasion, slide tangentially along wall away from threat rather than reversing straight into threat
			double tanA = Hydrogen4Math.normalizeAngle(toCenter + Math.PI / 2.0);
			double tanB = Hydrogen4Math.normalizeAngle(toCenter - Math.PI / 2.0);
			double scoreA = Math.cos(Hydrogen4Math.angleDiff(desiredHeading, tanA))
					- (Double.isFinite(threatAvoidHeading) ? Math.cos(Hydrogen4Math.angleDiff(tanA, threatAvoidHeading)) * 2.0 : 0.0);
			double scoreB = Math.cos(Hydrogen4Math.angleDiff(desiredHeading, tanB))
					- (Double.isFinite(threatAvoidHeading) ? Math.cos(Hydrogen4Math.angleDiff(tanB, threatAvoidHeading)) * 2.0 : 0.0);
			double slideTarget = distBoundary < HARD_BOUNDARY_MARGIN
					? Hydrogen4Math.normalizeAngle((scoreA >= scoreB ? tanA : tanB)
							+ Hydrogen4Math.angleDiff(scoreA >= scoreB ? tanA : tanB, toCenter) * 0.35)
					: (scoreA >= scoreB ? tanA : tanB);
			double t = 1.0 - Hydrogen4Math.clamp(
					(distBoundary - HARD_BOUNDARY_MARGIN * 0.65) / (SOFT_BOUNDARY_MARGIN - HARD_BOUNDARY_MARGIN * 0.65),
					0.0, 1.0);
			return Hydrogen4Math.normalizeAngle(
					desiredHeading + Hydrogen4Math.angleDiff(desiredHeading, slideTarget) * t * (0.5 + 0.5 * t));
		}
		if (distBoundary <= HARD_BOUNDARY_MARGIN) {
			return toCenter;
		}
		// Smooth blend toward center as we approach boundary
		double t = 1.0 - (distBoundary - HARD_BOUNDARY_MARGIN) / (SOFT_BOUNDARY_MARGIN - HARD_BOUNDARY_MARGIN);
		double delta = Hydrogen4Math.angleDiff(desiredHeading, toCenter);
		return Hydrogen4Math.normalizeAngle(desiredHeading + delta * t * t);
	}

	private double applyHorizontalObstacleAvoidance(
		Vec3 pos, double currentHeading, double speed, double desiredDepth, boolean highSpeedEvade,
		double desiredHeading, double threatAvoidHeading, long tick) {
		double scanDist = Hydrogen4Math.clamp(Math.max(520.0, Math.abs(speed) * 52.0), 520.0, 820.0);
		// During high-speed EVADE only steer around real islands/reefs (> -76m) so straight downwind velocity
		// is preserved while climbing smoothly over deeper banks.
		double refZ = highSpeedEvade ? pos.z()
				: (Double.isFinite(desiredDepth) ? Math.min(pos.z(), desiredDepth) : pos.z());
		double primaryCeiling = highSpeedEvade
				? Math.min(-42.0, Math.max(pos.z() - 22.0, -76.0))
				: Math.min(-42.0, Math.max(refZ - 26.0, -118.0));
		if (isCorridorSafe(pos.x(), pos.y(), currentHeading, desiredHeading, scanDist, primaryCeiling)) {
			return desiredHeading;
		}

		// Search outward first for deep channels (full scanDist, then shorter local escape at primaryCeiling),
		// before ever falling back to shallower shelves where deep water must strongly outscore alignment.
		double shortScan = Math.min(scanDist, 430.0);
		double[][] tiers = {
				{primaryCeiling, scanDist + 80.0},
				{primaryCeiling, shortScan},
				{-58.0, scanDist},
				{-38.0, shortScan},
				{-30.0, 360.0}
		};
		for (double[] tier : tiers) {
			double ceiling = tier[0];
			double tierDist = tier[1];
			boolean shallowFallback = ceiling > -45.0;
			double bestHeading = desiredHeading;
			double bestScore = Double.NEGATIVE_INFINITY;
			int bestSign = 0;
			for (int stepDeg = 15; stepDeg <= 165; stepDeg += 15) {
				for (int sign : new int[] {1, -1}) {
					double candidate = Hydrogen4Math.normalizeAngle(desiredHeading + sign * Math.toRadians(stepDeg));
					if (battleArea.distanceToBoundary(pos.x() + Math.sin(candidate) * 450.0,
							pos.y() + Math.cos(candidate) * 450.0) < 180.0) {
						continue;
					}
					if (!isCorridorSafe(pos.x(), pos.y(), currentHeading, candidate, tierDist, ceiling)) {
						continue;
					}
					double worstFloor = worstFloorAlongRay(pos.x(), pos.y(), candidate, 40.0, tierDist, 30.0);
					double alignDesired = Math.cos(Hydrogen4Math.angleDiff(candidate, desiredHeading));
					double alignCurrent = Math.cos(Hydrogen4Math.angleDiff(candidate, currentHeading));
					double depthScore = Math.min(-worstFloor, 350.0) * (shallowFallback ? 0.045 : 0.015);
					double shallowPenalty = (shallowFallback && worstFloor > -48.0) ? (worstFloor + 48.0) * 0.16 : 0.0;
					double lockBonus = (!highSpeedEvade && tick <= avoidTurnLockUntilTick && avoidTurnLockSign == sign)
							? 1.8 : 0.0;
					double threatCos = Double.isFinite(threatAvoidHeading)
							? Math.cos(Hydrogen4Math.angleDiff(candidate, threatAvoidHeading))
							: 0.0;
					double threatPenalty = threatCos > 0.0 ? threatCos * 4.5 : 0.0;
					double score = alignDesired * (shallowFallback ? 1.6 : 3.0) + alignCurrent * 0.65
							+ depthScore - shallowPenalty + lockBonus - threatPenalty;
					if (score > bestScore) {
						bestScore = score;
						bestHeading = candidate;
						bestSign = sign;
					}
				}
			}
			if (bestScore > Double.NEGATIVE_INFINITY) {
				if (!highSpeedEvade && bestSign != 0
						&& Math.abs(Hydrogen4Math.angleDiff(bestHeading, desiredHeading)) > Math.toRadians(28.0)) {
					avoidTurnLockSign = bestSign;
					avoidTurnLockUntilTick = tick + 350L;
				}
				return bestHeading;
			}
		}
		// Fallback: pick deepest direction strictly inside boundary (never aim out of bounds)
		double fallback = desiredHeading;
		double bestFallbackScore = Double.NEGATIVE_INFINITY;
		for (int i = 0; i < 24; i++) {
			double cand = i * (Hydrogen4Math.TWO_PI / 24.0);
			double wf = worstFloorAlongRay(pos.x(), pos.y(), cand, 40.0, 380.0, 30.0);
			double bnd = battleArea.distanceToBoundary(pos.x() + Math.sin(cand) * 380.0,
					pos.y() + Math.cos(cand) * 380.0);
			double outPenalty = bnd < 150.0 ? -2000.0 : 0.0;
			double s = -wf + Math.min(bnd, 650.0) * 0.25 + outPenalty
					+ Math.cos(Hydrogen4Math.angleDiff(cand, desiredHeading)) * 4.0;
			if (s > bestFallbackScore) {
				bestFallbackScore = s;
				fallback = cand;
			}
		}
		return fallback;
	}

	private boolean isCorridorSafe(
		double x, double y, double currentHeading, double candidate, double scanDist, double rockCeiling) {
		double worst = worstFloorAlongRay(x, y, candidate, 16.0, scanDist, 14.0);
		if (worst > rockCeiling) {
			return false;
		}
		// Check +/- 34m beam envelope plus turning-arc midpoint so 15 m/s turns never clip steep ledges
		double perpX = Math.cos(candidate) * 34.0;
		double perpY = -Math.sin(candidate) * 34.0;
		if (worstFloorAlongRay(x + perpX, y + perpY, candidate, 16.0, scanDist * 0.85, 16.0) > rockCeiling + 4.0
				|| worstFloorAlongRay(x - perpX, y - perpY, candidate, 16.0, scanDist * 0.85, 16.0) > rockCeiling + 4.0) {
			return false;
		}
		double halfTurn = Hydrogen4Math.normalizeAngle(currentHeading + Hydrogen4Math.angleDiff(currentHeading, candidate) * 0.5);
		return worstFloorAlongRay(x, y, halfTurn, 16.0, Math.min(scanDist * 0.55, 280.0), 16.0) <= rockCeiling + 6.0;
	}

	private double applyTerrainDepthSafety(
		Vec3 pos, double currentHeading, double desiredHeading, double speed, double sinkRate,
		double bowPitchDrop, double desiredDepth, double clearance, boolean allowOverPressure, boolean damaged) {
		double maxAbsSpeed = Math.max(Math.abs(speed), 3.0);
		double lookDist = Hydrogen4Math.clamp(maxAbsSpeed * 52.0, 320.0, 840.0);

		double shallowestFloor = terrain.elevationAt(pos.x(), pos.y());
		// Sample full submarine hull box (+/- 40m fore/aft, +/- 12m beam) against underwater spires
		double sinC = Math.sin(currentHeading);
		double cosC = Math.cos(currentHeading);
		double beamX = Math.cos(currentHeading) * 14.0;
		double beamY = -Math.sin(currentHeading) * 14.0;
		shallowestFloor = Math.max(shallowestFloor, terrain.elevationAt(pos.x() + sinC * 40.0, pos.y() + cosC * 40.0));
		shallowestFloor = Math.max(shallowestFloor, terrain.elevationAt(pos.x() - sinC * 40.0, pos.y() - cosC * 40.0));
		shallowestFloor = Math.max(shallowestFloor, terrain.elevationAt(pos.x() + beamX, pos.y() + beamY));
		shallowestFloor = Math.max(shallowestFloor, terrain.elevationAt(pos.x() - beamX, pos.y() - beamY));

		// Current heading scans turning inertia distance across full 3-ray +/- 34m hull corridor
		double turnLagDist = Hydrogen4Math.clamp(maxAbsSpeed * (damaged ? 28.0 : 21.0), 210.0, 440.0);
		shallowestFloor = Math.max(shallowestFloor,
				worstFloorCorridor(pos.x(), pos.y(), currentHeading, 16.0, turnLagDist, 14.0, 34.0));
		shallowestFloor = Math.max(shallowestFloor,
				worstFloorCorridor(pos.x(), pos.y(), desiredHeading, 16.0, lookDist * 0.85, 16.0, 34.0));

		double safeCeiling = shallowestFloor + clearance + (sinkRate > 0.5 ? bowPitchDrop * 0.5 : 0.0);
		return clampSubDepth(Math.max(desiredDepth, safeCeiling), allowOverPressure);
	}

	private double worstFloorCorridor(
		double x, double y, double heading, double minDist, double maxDist, double step, double halfBeam) {
		double worst = worstFloorAlongRay(x, y, heading, minDist, maxDist, step);
		double perpX = Math.cos(heading) * halfBeam;
		double perpY = -Math.sin(heading) * halfBeam;
		worst = Math.max(worst, worstFloorAlongRay(x + perpX, y + perpY, heading, minDist, maxDist * 0.90, step * 1.2));
		worst = Math.max(worst, worstFloorAlongRay(x - perpX, y - perpY, heading, minDist, maxDist * 0.90, step * 1.2));
		return worst;
	}

	private double worstFloorAlongRay(
		double x, double y, double heading, double minDist, double maxDist, double step) {
		double sinH = Math.sin(heading);
		double cosH = Math.cos(heading);
		double worst = Double.NEGATIVE_INFINITY;
		for (double d = minDist; d <= maxDist; d += step) {
			double f = terrain.elevationAt(x + sinH * d, y + cosH * d);
			if (f > worst) {
				worst = f;
			}
		}
		return worst;
	}

	private void applyActuators(
		Pose pose, Velocity vel, double currentSpeed, double desiredHeading, double desiredDepth,
		double desiredSpeed, boolean clutchEngaged, boolean urgentDepth, double maxRudderLimit,
		SubmarineOutput output) {

		double rudderCap = Hydrogen4Math.clamp(maxRudderLimit, 0.1, MAX_NO_STALL_DEFLECTION);
		double yawRate = vel.angular().z();
		double absSpeed = Math.abs(currentSpeed);
		double leadSeconds = Hydrogen4Math.clamp(1.8 + 0.16 * absSpeed, 1.8, 4.2);
		double predictedHeading = Hydrogen4Math.normalizeAngle(pose.heading() + yawRate * leadSeconds);
		double headingErr = Hydrogen4Math.angleDiff(predictedHeading, desiredHeading);
		double rudder = Hydrogen4Math.clamp(headingErr / Math.toRadians(22.0), -rudderCap, rudderCap);

		// Heave-damped depth & pitch PD control (never stall planes beyond 0.5556 or breach z = 0)
		double z = pose.position().z();
		double vz = vel.linear().z();
		double predictedZ = z + vz * 2.2;
		double depthErr = desiredDepth - predictedZ; // > 0 means climb
		double rawDepthErr = desiredDepth - z;
		double maxClimbRate = urgentDepth ? 6.2 : 3.2;
		double gain = urgentDepth ? (rawDepthErr > 10.0 ? 0.26 : 0.20) : 0.11;
		double desiredVz = Hydrogen4Math.clamp(depthErr * gain, -5.5, maxClimbRate);
		double targetPitch;
		if (absSpeed >= 2.2) {
			double ratio = Hydrogen4Math.clamp(desiredVz / Math.max(absSpeed, 2.2), -0.40, 0.40);
			targetPitch = Math.asin(ratio);
		} else {
			targetPitch = Hydrogen4Math.clamp(depthErr / 90.0, -Math.toRadians(18.0), Math.toRadians(18.0));
		}
		double pitchLead = pose.pitch() + vel.angular().y() * 1.3;
		double sternPlanes = Hydrogen4Math.clamp((targetPitch - pitchLead) / Math.toRadians(11.0),
				-MAX_NO_STALL_DEFLECTION, MAX_NO_STALL_DEFLECTION);

		// Keep ballast quiet (0.5 neutral) unless emergency climb/dive, surface overshoot guard, or slow hover
		double ballast = 0.5;
		if (z > -42.0 && (vz > 0.0 || rawDepthErr < -1.0)) {
			ballast = z > -24.0 ? 0.14 : 0.26;
		} else if (urgentDepth && Math.abs(rawDepthErr) > 14.0) {
			if (rawDepthErr > 0.0 && vz < 3.6 && z < -42.0) {
				ballast = 0.90;
			} else if (rawDepthErr < 0.0) {
				ballast = 0.12;
			}
		} else if (absSpeed < 2.2 && Math.abs(rawDepthErr) > 20.0) {
			ballast = Hydrogen4Math.clamp(0.5 + rawDepthErr / 140.0, 0.25, 0.72);
		}

		output.setRudder(rudder);
		output.setSternPlanes(sternPlanes);
		output.setBallast(ballast);

		if (!clutchEngaged) {
			output.setEngineClutch(false);
			output.setThrottle(0.0);
		} else {
			output.setEngineClutch(true);
			double maxSpd = Math.max(config.maxSubSpeed(), 1.0);
			double throttle;
			if (desiredSpeed < 0.0) {
				throttle = Hydrogen4Math.clamp(desiredSpeed / 3.0, -1.0, 0.0);
			} else {
				double ff = Math.pow(Hydrogen4Math.clamp(desiredSpeed / maxSpd, 0.0, 1.0), 2.0);
				double err = desiredSpeed - currentSpeed;
				throttle = Hydrogen4Math.clamp(ff + err * 0.14, 0.0, 1.0);
			}
			output.setThrottle(throttle);
		}
	}
}
