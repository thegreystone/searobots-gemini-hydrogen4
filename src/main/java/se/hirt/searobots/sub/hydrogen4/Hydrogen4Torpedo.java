package se.hirt.searobots.sub.hydrogen4;

import se.hirt.searobots.api.BattleArea;
import se.hirt.searobots.api.CurrentField;
import se.hirt.searobots.api.MatchConfig;
import se.hirt.searobots.api.Pose;
import se.hirt.searobots.api.SonarContact;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.TorpedoController;
import se.hirt.searobots.api.TorpedoInput;
import se.hirt.searobots.api.TorpedoLaunchContext;
import se.hirt.searobots.api.TorpedoOutput;
import se.hirt.searobots.api.Vec3;

import java.util.ArrayList;
import java.util.List;

/**
 * Clean-room autonomous torpedo controller for Gemini Hydrogen 4.
 * <p>
 * Combines stealth passive transit with delayed terminal 1 Hz active acquisition, 3D ground-frame
 * alpha-beta target filtering, passive-bearing LOS rate Proportional Navigation, ocean current
 * compensation, fin-stall-free rate-damped control, own-ship acoustic exclusion, terrain-hugging
 * ridge traversal / island avoidance, tight re-attack throttling, and manual CPA detonation.
 */
public final class Hydrogen4Torpedo implements TorpedoController {

	private static final double MAX_NO_STALL_FIN = 30.0 / 45.0; // 0.6667 before TorpedoPhysics stall
	private static final double MIN_SURFACE_DEPTH = -10.0;
	private static final double MAX_TARGET_SPEED = 16.5;

	private record BearingSample(double timeSec, double bearing) {
	}

	private MatchConfig config;
	private TerrainMap terrain;
	private BattleArea battleArea;
	private CurrentField currentField = new CurrentField(List.of());

	// Target estimate in world ground coordinates
	private boolean hasTarget;
	private double targetX;
	private double targetY;
	private double targetZ = -180.0;
	private double targetVx;
	private double targetVy;
	private double targetHeading = Double.NaN;
	private boolean needEarlyPing;

	// Own-ship dead-reckoning exclusion zone (prevent self-homing after 5s arming window)
	private double launchX;
	private double launchY;
	private double initialTargetX;
	private double initialTargetY;
	private double launchBearing;
	private double launchDirX;
	private double launchDirY;
	private double initialDist = 1600.0;
	private double ownX;
	private double ownY;
	private double ownHeading;
	private double ownBreakHeading;
	private double ownSpeed;
	private boolean hasOwnShipModel;

	// Optional island detour waypoints supplied by launcher
	private final List<Vec3> detourWaypoints = new ArrayList<>();
	private int detourIndex;

	// Tracking & guidance state
	private double elapsedSeconds;
	private double lastActiveFixTime = -1000.0;
	private double prevActiveFixX = Double.NaN;
	private double prevActiveFixY = Double.NaN;
	private double prevActiveFixZ = Double.NaN;
	private double prevActiveFixTime = -1000.0;
	private double lastAnyFixTime = -1000.0;
	private double searchAnchorX;
	private double searchAnchorY;
	private boolean searchMode;
	private double searchStartTime = -1000.0;
	private double expectedInterceptSec = 140.0;
	private boolean inertMode;
	private int searchDirection = 1;
	private final List<BearingSample> passiveBearings = new ArrayList<>();
	private double smoothedLosRate;
	private double lastLosUpdateTime = -1000.0;
	private double minApproachDist = Double.POSITIVE_INFINITY;
	private double prevCenterDist = Double.POSITIVE_INFINITY;
	private boolean reattackCoasting;
	private int activeLockCount;

	@Override
	public void onLaunch(TorpedoLaunchContext context) {
		this.config = context.config();
		this.terrain = context.terrain();
		this.battleArea = config.battleArea();
		this.launchX = context.launchPosition().x();
		this.launchY = context.launchPosition().y();
		this.ownX = this.launchX;
		this.ownY = this.launchY;
		this.ownHeading = context.launchHeading();
		this.ownBreakHeading = Hydrogen4Math.normalizeAngle(context.launchHeading() + Math.PI / 2.0);
		this.ownSpeed = 6.0;

		parseMissionData(context.missionData(), context);
		if (!hasTarget) {
			// Fallback: search ahead along launch vector
			this.targetX = context.launchPosition().x() + Math.sin(context.launchHeading()) * 1600.0;
			this.targetY = context.launchPosition().y() + Math.cos(context.launchHeading()) * 1600.0;
			this.targetZ = Hydrogen4Math.clamp(context.launchPosition().z(), -280.0, -40.0);
			this.hasTarget = true;
			this.needEarlyPing = true;
		}
		this.searchAnchorX = this.targetX;
		this.searchAnchorY = this.targetY;
		this.initialTargetX = this.targetX;
		this.initialTargetY = this.targetY;
		this.initialDist = Math.max(100.0, Hydrogen4Math.dist2D(this.launchX, this.launchY, this.targetX, this.targetY));
		this.launchBearing = Hydrogen4Math.bearing(this.launchX, this.launchY, this.targetX, this.targetY);
		this.launchDirX = Math.sin(this.launchBearing);
		this.launchDirY = Math.cos(this.launchBearing);
		this.expectedInterceptSec = this.initialDist / 21.0 + 18.0;
		this.lastAnyFixTime = 0.0;
	}

	private void parseMissionData(String data, TorpedoLaunchContext context) {
		if (data == null || data.isBlank()) {
			return;
		}
		String[] parts = data.split("\\|", -1);
		if (parts.length < 5) {
			return;
		}
		try {
			targetX = Double.parseDouble(parts[0]);
			targetY = Double.parseDouble(parts[1]);
			targetZ = Double.parseDouble(parts[2]);
			targetVx = Double.parseDouble(parts[3]);
			targetVy = Double.parseDouble(parts[4]);
			double spd = Math.hypot(targetVx, targetVy);
			if (spd > 0.8) {
				targetHeading = Hydrogen4Math.normalizeAngle(Math.atan2(targetVx, targetVy));
			}
			hasTarget = Double.isFinite(targetX) && Double.isFinite(targetY) && Double.isFinite(targetZ);

			if (parts.length >= 11) {
				ownX = Double.parseDouble(parts[5]);
				ownY = Double.parseDouble(parts[6]);
				ownHeading = Double.parseDouble(parts[7]);
				ownSpeed = Double.parseDouble(parts[8]);
				ownBreakHeading = Double.parseDouble(parts[9]);
				needEarlyPing = "1".equals(parts[10].trim());
				hasOwnShipModel = Double.isFinite(ownX) && Double.isFinite(ownY);
			}
			if (parts.length >= 12 && !parts[11].isBlank()) {
				String[] wps = parts[11].split(";");
				for (String wp : wps) {
					String[] c = wp.split(",");
					if (c.length == 3) {
						detourWaypoints.add(new Vec3(Double.parseDouble(c[0]), Double.parseDouble(c[1]),
								Double.parseDouble(c[2])));
					}
				}
			}
			if (parts.length >= 13 && !parts[12].isBlank()) {
				currentField = AcousticModel.decodeCurrents(parts[12]);
			}
		} catch (NumberFormatException ignored) {
			hasTarget = false;
		}
	}

	@Override
	public void onTick(TorpedoInput input, TorpedoOutput output) {
		double dt = input.deltaTimeSeconds();
		elapsedSeconds += dt;

		Pose pose = input.self();
		Vec3 pos = pose.position();
		Vec3 groundVel = input.groundVelocity();
		Vec3 waterVel = input.velocity().linear();
		double curX = groundVel.x() - waterVel.x();
		double curY = groundVel.y() - waterVel.y();

		// 1. Advance dead-reckoned target and own-ship models (damp stale velocity past 12s so juking targets don't cause 1.5km ghost drift)
		double activeStaleSec = Math.max(0.0, elapsedSeconds - Math.max(0.0, lastActiveFixTime));
		if (activeStaleSec > 12.0) {
			double decay = Math.exp(-dt * 0.055);
			targetVx *= decay;
			targetVy *= decay;
		}
		targetX += targetVx * dt;
		targetY += targetVy * dt;
		advanceOwnShipModel(dt);

		// 2. Process active sonar returns
		boolean gotActiveHit = processActiveReturns(input, pos);

		// 3. Process passive sonar contacts (50 Hz bearing rate + lateral lock)
		boolean gotPassiveHit = processPassiveContacts(input, pos, gotActiveHit);

		if (gotActiveHit) {
			lastAnyFixTime = elapsedSeconds;
			searchMode = false;
			searchStartTime = -1000.0;
			searchAnchorX = targetX;
			searchAnchorY = targetY;
		} else if (gotPassiveHit && !searchMode) {
			lastAnyFixTime = elapsedSeconds;
		}

		// Go safely inert ONLY if search drags on > 55s fruitless, if blind torpedo turns retrograde back onto own launch corridor,
		// or if chase runs near max endurance with no active lock (guarantees zero own-ship fratricide without cutting off fast chases).
		if (!inertMode) {
			boolean blindPastTarget = lastActiveFixTime < 0.0
					&& elapsedSeconds > Math.max(150.0, initialDist / 14.0 + 85.0)
					&& searchMode && searchStartTime >= 0.0 && (elapsedSeconds - searchStartTime) > 30.0;
			boolean fruitlessSearch = searchMode && searchStartTime >= 0.0
					&& (elapsedSeconds - searchStartTime) > 55.0
					&& (elapsedSeconds - lastActiveFixTime) > 55.0;
			boolean lostTrackLong = lastActiveFixTime >= 0.0
					&& (elapsedSeconds - lastActiveFixTime) > 38.0
					&& (elapsedSeconds - lastAnyFixTime) > 24.0;
			double cosFromLaunch = Math.cos(Hydrogen4Math.angleDiff(pose.heading(), launchBearing));
			double alongAxis = (pos.x() - launchX) * launchDirX + (pos.y() - launchY) * launchDirY;
			double distToLaunchNow = Hydrogen4Math.dist2D(pos.x(), pos.y(), launchX, launchY);
			boolean retrogradeBackToOwn = (lastActiveFixTime < 0.0 || (elapsedSeconds - lastActiveFixTime) > 5.0)
					&& elapsedSeconds >= 18.0 && cosFromLaunch < -0.35
					&& (alongAxis < Math.min(240.0, initialDist * 0.25) || distToLaunchNow < 420.0);
			boolean overMaxChase = (elapsedSeconds > 245.0
					&& (Hydrogen4Math.dist2D(pos.x(), pos.y(), targetX, targetY) > 450.0 || cosFromLaunch < -0.25))
					|| (elapsedSeconds > 215.0 && (elapsedSeconds - lastActiveFixTime) > 40.0);
			if (blindPastTarget || fruitlessSearch || lostTrackLong || retrogradeBackToOwn || overMaxChase) {
				inertMode = true;
				searchMode = true;
				reattackCoasting = false;
			}
		}
		if (inertMode) {
			output.setThrottle(0.0);
			output.setRudder(0.0);
			double floorNow = terrain != null ? terrain.elevationAt(pos.x(), pos.y()) : -500.0;
			double safeHoldZ = Math.max(Math.min(pos.z(), -110.0), floorNow + 42.0);
			double pitchTarget = Hydrogen4Math.clamp((safeHoldZ - pos.z()) * 0.03, -0.15, 0.25);
			double pitchRate = input.velocity().angular().y();
			double stern = Hydrogen4Math.clamp((pitchTarget - pose.pitch() - pitchRate * 0.25) / Math.toRadians(14.0),
					-MAX_NO_STALL_FIN, MAX_NO_STALL_FIN);
			output.setSternPlanes(stern);
			return;
		}

		// 4. Advance detour waypoints if present and clear
		while (detourIndex < detourWaypoints.size()) {
			Vec3 wp = detourWaypoints.get(detourIndex);
			double dWp = Hydrogen4Math.dist2D(pos.x(), pos.y(), wp.x(), wp.y());
			boolean directClear = terrain == null
					|| !AcousticModel.pathBlockedByShallow(terrain, pos.x(), pos.y(), targetX, targetY, -18.0);
			if (dWp < 180.0 || directClear) {
				detourIndex++;
			} else {
				break;
			}
		}

		// 5. Check manual CPA detonation (catches 5.5m - 22m near misses on abeam/vertical passes)
		if (shouldManualDetonate(pose, groundVel, gotActiveHit)) {
			output.detonate();
			return;
		}

		double distToTarget = Hydrogen4Math.dist2D(pos.x(), pos.y(), targetX, targetY);

		// 6. Active sonar ping policy: silent transit, check periodically inside 2350m using true active fix age, rapid terminal pings inside 1200m
		double activeThreshold = needEarlyPing ? 1850.0 : 1200.0;
		double activeAgeNow = elapsedSeconds - Math.max(0.0, lastActiveFixTime);
		boolean wantPing = searchMode || distToTarget <= activeThreshold
				|| (activeAgeNow > 12.0 && distToTarget <= 2350.0);
		if (wantPing && input.activeSonarCooldownTicks() == 0) {
			output.activeSonarPing();
		}

		// 7. Enter search mode if we overran predicted point with stale evidence
		if (!searchMode && distToTarget < 240.0 && elapsedSeconds - lastActiveFixTime > 5.0
				&& elapsedSeconds - lastAnyFixTime > 4.0) {
			searchMode = true;
			searchStartTime = elapsedSeconds;
			targetVx *= 0.25;
			targetVy *= 0.25;
			searchDirection = (elapsedSeconds % 2.0 < 1.0) ? 1 : -1;
		}

		// 8. Compute aim / intercept point
		double aimX;
		double aimY;
		double aimZ;
		String phase;

		if (detourIndex < detourWaypoints.size()) {
			Vec3 wp = detourWaypoints.get(detourIndex);
			aimX = wp.x();
			aimY = wp.y();
			aimZ = wp.z();
			phase = "DETOUR";
		} else if (searchMode) {
			double orbitBearing = Hydrogen4Math.bearing(searchAnchorX, searchAnchorY, pos.x(), pos.y())
					+ searchDirection * Math.toRadians(65.0);
			double maxSearchR = lastActiveFixTime < 0.0 ? 780.0 : 950.0;
			double searchRadius = Hydrogen4Math.clamp(210.0 + (elapsedSeconds - lastAnyFixTime) * 18.0, 210.0,
					maxSearchR);
			aimX = searchAnchorX + Math.sin(orbitBearing) * searchRadius;
			aimY = searchAnchorY + Math.cos(orbitBearing) * searchRadius;
			aimZ = Hydrogen4Math.clamp(targetZ, -320.0, -40.0);
			phase = "SEARCH";
		} else {
			double groundSpeed = Math.max(Math.hypot(groundVel.x(), groundVel.y()), Math.max(input.speed(), 12.0));
			double tGo = Hydrogen4Math.solveInterceptTime(targetX - pos.x(), targetY - pos.y(), targetVx, targetVy,
					groundSpeed);
			// Apply high lead when active-locked or launched with fresh track; slightly more conservative when uncertain
			double leadFactor = (elapsedSeconds - lastActiveFixTime < 6.0 || !needEarlyPing) ? 0.96 : 0.72;
			aimX = targetX + targetVx * tGo * leadFactor;
			aimY = targetY + targetVy * tGo * leadFactor;
			aimZ = targetZ;
			phase = distToTarget < 500.0 ? "TERMINAL" : "TRANSIT";
		}

		// Keep aim inside battle area
		if (battleArea != null && !battleArea.contains(aimX, aimY)) {
			double toAim = Hydrogen4Math.bearing(0.0, 0.0, aimX, aimY);
			double safeR = Math.max(500.0, battleArea.extent() - 250.0);
			aimX = Math.sin(toAim) * safeR;
			aimY = Math.cos(toAim) * safeR;
		}

		// 9. Compute desired ground bearing + conservative passive LOS lead refinement between pings
		double groundBearing = Hydrogen4Math.bearing(pos.x(), pos.y(), aimX, aimY);
		if (!searchMode && detourIndex >= detourWaypoints.size() && distToTarget < 450.0
				&& elapsedSeconds - lastLosUpdateTime < 0.6 && Math.abs(smoothedLosRate) < 0.30) {
			double losGain = (elapsedSeconds - lastActiveFixTime > 1.2) ? 0.50 : 0.20;
			groundBearing = Hydrogen4Math.normalizeAngle(
					groundBearing + Hydrogen4Math.clamp(smoothedLosRate * losGain, -0.28, 0.28));
		}

		// Avoid shallow islands horizontally before climbing into zero-depth shore
		groundBearing = applyIslandAvoidance(pos, pose.heading(), groundBearing);

		// Compensate ocean current at torpedo's depth
		double waterDesiredHeading = Hydrogen4Math.compensateCurrentHeading(groundBearing,
				Math.max(input.speed(), 6.0), curX, curY);

		// 10. Throttle & re-attack speed modulation
		double headingErr = Hydrogen4Math.angleDiff(pose.heading(), waterDesiredHeading);
		double throttle = 1.0;
		if (!searchMode && distToTarget < 280.0 && Math.abs(headingErr) > Math.toRadians(72.0)
				&& input.speed() > 10.0) {
			reattackCoasting = true;
		} else if (reattackCoasting && (Math.abs(headingErr) < Math.toRadians(35.0) || input.speed() <= 8.5)) {
			reattackCoasting = false;
		}
		if (reattackCoasting) {
			throttle = 0.0; // tighten turn radius from ~180m to ~60m and save fuel
		}
		output.setThrottle(throttle);

		// 11. Fin-stall-free rate-damped rudder & stern planes
		double yawRate = input.velocity().angular().z();
		double rudderLead = Math.toRadians(16.0);
		double rudder = Hydrogen4Math.clamp((headingErr - yawRate * 0.30) / rudderLead, -MAX_NO_STALL_FIN,
				MAX_NO_STALL_FIN);
		output.setRudder(rudder);

		double minClimbPitch = applyTerrainDepthSafety(pos, pose.heading(), groundBearing, aimZ, distToTarget);
		double horizDist = Math.max(Hydrogen4Math.dist2D(pos.x(), pos.y(), aimX, aimY), 22.0);
		double safeAimZ = Hydrogen4Math.clamp(aimZ, -660.0, MIN_SURFACE_DEPTH);
		double depthErr = safeAimZ - pos.z();
		double trackPitch = Math.atan2(depthErr, Math.min(horizDist, 140.0));
		double desiredPitch = Hydrogen4Math.clamp(Math.max(minClimbPitch, trackPitch), -Math.toRadians(38.0),
				Math.toRadians(38.0));
		if (input.speed() < 11.0) {
			// Counteract negative buoyancy when coasting slow
			desiredPitch = Math.min(Math.toRadians(38.0), desiredPitch + Math.toRadians(4.5));
		}
		double pitchRate = input.velocity().angular().y();
		double sternPlanes = Hydrogen4Math.clamp((desiredPitch - pose.pitch() - pitchRate * 0.25) / Math.toRadians(13.0),
				-MAX_NO_STALL_FIN, MAX_NO_STALL_FIN);
		output.setSternPlanes(sternPlanes);

		output.publishTarget(aimX, aimY, safeAimZ);
		output.publishDiagnostics(targetX, targetY, targetZ, targetHeading, Math.hypot(targetVx, targetVy), aimX, aimY,
				safeAimZ, phase);
	}

	private void advanceOwnShipModel(double dt) {
		if (!hasOwnShipModel || elapsedSeconds > 24.0) {
			return;
		}
		double turnStep = Hydrogen4Math.angleDiff(ownHeading, ownBreakHeading);
		double maxTurn = 0.11 * dt;
		ownHeading = Hydrogen4Math.normalizeAngle(ownHeading + Hydrogen4Math.clamp(turnStep, -maxTurn, maxTurn));
		double spd = Math.max(3.0, ownSpeed);
		ownX += Math.sin(ownHeading) * spd * dt;
		ownY += Math.cos(ownHeading) * spd * dt;
	}

	private boolean isOwnShipCandidate(double candX, double candY, double candBearing) {
		if (!hasOwnShipModel) {
			return false;
		}
		double modelTime = Math.min(elapsedSeconds, 45.0);
		double ownRadius = Math.min(780.0, 220.0 + 14.0 * modelTime);
		double distToLaunch = Hydrogen4Math.dist2D(candX, candY, launchX, launchY);
		double distToTarget = Hydrogen4Math.dist2D(candX, candY, targetX, targetY);
		double distToInitialTarget = Hydrogen4Math.dist2D(candX, candY, initialTargetX, initialTargetY);

		// Compute distance to possible own-ship escape corridor from dead-reckoned ownX up to maxSubSpeed
		double fastReach = Math.max(0.0, (config.maxSubSpeed() - Math.max(3.0, ownSpeed)) * Math.min(elapsedSeconds, 28.0));
		double fastX = ownX + Math.sin(ownBreakHeading) * fastReach;
		double fastY = ownY + Math.cos(ownBreakHeading) * fastReach;
		double segDx = fastX - ownX;
		double segDy = fastY - ownY;
		double segLenSq = segDx * segDx + segDy * segDy;
		double t = segLenSq > 1.0
				? Hydrogen4Math.clamp(((candX - ownX) * segDx + (candY - ownY) * segDy) / segLenSq, 0.0, 1.0)
				: 0.0;
		double closestOwnX = ownX + t * segDx;
		double closestOwnY = ownY + t * segDy;
		double distToOwnCorridor = Hydrogen4Math.dist2D(candX, candY, closestOwnX, closestOwnY);

		if (distToOwnCorridor < ownRadius && distToTarget > 320.0 && (elapsedSeconds < 48.0 || distToInitialTarget > 650.0)) {
			return true;
		}
		if (elapsedSeconds < 26.0 && distToOwnCorridor < 580.0) {
			return true;
		}
		// Never acquire near own launch corridor or rear hemisphere if we have never acquired downrange target yet
		if (lastActiveFixTime < 0.0) {
			double maxOwnReach = config.maxSubSpeed() * Math.min(elapsedSeconds, 45.0) + 220.0;
			if (distToOwnCorridor < 680.0 || distToLaunch < Math.min(780.0, maxOwnReach)
					|| (distToLaunch < maxOwnReach && distToInitialTarget > 650.0)) {
				return true;
			}
			double initDist = Hydrogen4Math.dist2D(launchX, launchY, initialTargetX, initialTargetY);
			if (initDist > 850.0) {
				double ux = (initialTargetX - launchX) / initDist;
				double uy = (initialTargetY - launchY) / initDist;
				double along = (candX - launchX) * ux + (candY - launchY) * uy;
				if (along < Math.min(480.0, initDist * 0.35) || distToLaunch < Math.min(820.0, initDist * 0.50)) {
					return true;
				}
			}
		}
		// Even in late search mode, avoid acquiring near launch corridor unless target started right there
		if (searchMode && distToLaunch < 620.0 && distToInitialTarget > 850.0) {
			return true;
		}
		return false;
	}

	private boolean processActiveReturns(TorpedoInput input, Vec3 pos) {
		List<SonarContact> returns = input.activeSonarReturns();
		if (returns.isEmpty()) {
			return false;
		}

		double gateRadius;
		if (lastActiveFixTime < 0.0) {
			gateRadius = Math.min(2400.0, Math.max(420.0, 320.0 + 24.0 * elapsedSeconds));
		} else {
			double dtSince = Math.max(0.0, elapsedSeconds - lastActiveFixTime);
			gateRadius = searchMode ? 1150.0
					: Hydrogen4Math.clamp(170.0 + 28.0 * dtSince, 170.0, 1050.0);
		}

		SonarContact best = null;
		double bestErr = Double.MAX_VALUE;
		double bestX = 0.0;
		double bestY = 0.0;

		for (SonarContact c : returns) {
			if (c.classification() == SonarContact.Classification.TORPEDO || c.range() <= 0.0) {
				continue;
			}
			double fx = pos.x() + Math.sin(c.bearing()) * c.range();
			double fy = pos.y() + Math.cos(c.bearing()) * c.range();
			if (isOwnShipCandidate(fx, fy, c.bearing())) {
				continue;
			}
			// Guard against sudden target swap if we already hold a solid continuous track (allow noisy long-range azimuth jitter)
			if (activeLockCount >= 3 && Double.isFinite(prevActiveFixX)) {
				double dtJump = Math.max(0.5, elapsedSeconds - prevActiveFixTime);
				if (dtJump < 2.5 && Hydrogen4Math.dist2D(fx, fy, prevActiveFixX, prevActiveFixY) > 220.0 + 38.0 * dtJump) {
					continue;
				}
			}
			double refX = searchMode ? searchAnchorX : targetX;
			double refY = searchMode ? searchAnchorY : targetY;
			double err = Hydrogen4Math.dist2D(fx, fy, refX, refY);
			if (err <= gateRadius && err < bestErr) {
				bestErr = err;
				best = c;
				bestX = fx;
				bestY = fy;
			}
		}

		if (best == null) {
			return false;
		}

		// Update 3D position and filtered velocity
		double dtFix = elapsedSeconds - prevActiveFixTime;
		if (Double.isFinite(prevActiveFixX) && dtFix >= 0.75 && dtFix <= 14.0) {
			double rawVx = (bestX - prevActiveFixX) / dtFix;
			double rawVy = (bestY - prevActiveFixY) / dtFix;
			double rawSpd = Math.hypot(rawVx, rawVy);
			if (rawSpd > MAX_TARGET_SPEED) {
				double scale = MAX_TARGET_SPEED / rawSpd;
				rawVx *= scale;
				rawVy *= scale;
			}
			double velBlend = prevActiveFixTime < 0 ? 1.0 : 0.55;
			targetVx = targetVx * (1.0 - velBlend) + rawVx * velBlend;
			targetVy = targetVy * (1.0 - velBlend) + rawVy * velBlend;
			double spd = Math.hypot(targetVx, targetVy);
			if (spd > 0.8) {
				targetHeading = Hydrogen4Math.normalizeAngle(Math.atan2(targetVx, targetVy));
			}
		}

		double posBlend = (elapsedSeconds - lastActiveFixTime > 4.0) ? 0.90 : 0.78;
		targetX = targetX * (1.0 - posBlend) + bestX * posBlend;
		targetY = targetY * (1.0 - posBlend) + bestY * posBlend;

		if (Double.isFinite(best.estimatedDepth())) {
			double estZ = Hydrogen4Math.clamp(best.estimatedDepth(), -650.0, -5.0);
			targetZ = targetZ * 0.25 + estZ * 0.75;
		}

		prevActiveFixX = bestX;
		prevActiveFixY = bestY;
		prevActiveFixZ = targetZ;
		prevActiveFixTime = elapsedSeconds;
		lastActiveFixTime = elapsedSeconds;
		activeLockCount++;
		return true;
	}

	private boolean processPassiveContacts(TorpedoInput input, Vec3 pos, boolean activeHitThisTick) {
		List<SonarContact> contacts = input.sonarContacts();
		if (contacts.isEmpty()) {
			return false;
		}

		double expectedBearing = searchMode
				? Hydrogen4Math.bearing(pos.x(), pos.y(), searchAnchorX, searchAnchorY)
				: Hydrogen4Math.bearing(pos.x(), pos.y(), targetX, targetY);
		SonarContact best = null;
		double bestScore = Double.NEGATIVE_INFINITY;

		for (SonarContact c : contacts) {
			if (c.classification() == SonarContact.Classification.TORPEDO) {
				continue;
			}
			// Check if passive bearing matches own-ship direction while target is elsewhere
			if (hasOwnShipModel) {
				double ownBrg = Hydrogen4Math.bearing(pos.x(), pos.y(), ownX, ownY);
				double ownDiff = Math.abs(Hydrogen4Math.angleDiff(ownBrg, c.bearing()));
				double tgtDiff = Math.abs(Hydrogen4Math.angleDiff(expectedBearing, c.bearing()));
				if (ownDiff < Math.toRadians(28.0) && tgtDiff > Math.toRadians(30.0)) {
					continue;
				}
			}
			double align = Math.cos(Hydrogen4Math.angleDiff(expectedBearing, c.bearing()));
			double maxCone = searchMode ? Math.cos(Math.toRadians(75.0)) : Math.cos(Math.toRadians(45.0));
			if (align < maxCone) {
				continue;
			}
			double score = align * 40.0 + c.signalExcess()
					+ (c.classification() == SonarContact.Classification.SUBMARINE ? 15.0 : 0.0);
			if (score > bestScore) {
				bestScore = score;
				best = c;
			}
		}

		if (best == null) {
			return false;
		}

		// Record passive bearing history for LOS rate calculation
		passiveBearings.add(new BearingSample(elapsedSeconds, best.bearing()));
		while (passiveBearings.size() > 30
				|| (!passiveBearings.isEmpty() && elapsedSeconds - passiveBearings.getFirst().timeSec() > 0.8)) {
			passiveBearings.removeFirst();
		}
		if (passiveBearings.size() >= 6) {
			BearingSample oldest = passiveBearings.getFirst();
			BearingSample newest = passiveBearings.getLast();
			double span = newest.timeSec() - oldest.timeSec();
			if (span >= 0.25) {
				double rawRate = Hydrogen4Math.angleDiff(oldest.bearing(), newest.bearing()) / span;
				smoothedLosRate = smoothedLosRate * 0.65 + rawRate * 0.35;
				lastLosUpdateTime = elapsedSeconds;
			}
		}

		// Only refine lateral position from passive bearing if we already hold a recent downrange active lock
		// and are not in blind searchMode (prevents passive homing onto loud own ship during turn-backs).
		if (!searchMode && !activeHitThisTick && lastActiveFixTime >= 0.0
				&& (elapsedSeconds - lastActiveFixTime) < 4.5 && best.signalExcess() >= 18.0) {
			double dist = Hydrogen4Math.dist2D(pos.x(), pos.y(), targetX, targetY);
			if (dist > 45.0) {
				double rayX = pos.x() + Math.sin(best.bearing()) * dist;
				double rayY = pos.y() + Math.cos(best.bearing()) * dist;
				double initDist = Hydrogen4Math.dist2D(launchX, launchY, initialTargetX, initialTargetY);
				if (initDist <= 900.0
						|| Hydrogen4Math.dist2D(launchX, launchY, rayX, rayY) >= Math.min(700.0, initDist * 0.45)) {
					double weight = best.signalExcess() >= 28.0 ? 0.30 : 0.14;
					targetX = targetX * (1.0 - weight) + rayX * weight;
					targetY = targetY * (1.0 - weight) + rayY * weight;
				}
			}
		}
		return true;
	}

	private boolean shouldManualDetonate(Pose pose, Vec3 groundVel, boolean gotActiveHit) {
		if (elapsedSeconds < 7.0 || !hasTarget || searchMode || activeLockCount < 2) {
			return false;
		}
		if (elapsedSeconds - lastActiveFixTime > 1.1) {
			return false;
		}
		Vec3 pos = pose.position();
		if (isOwnShipCandidate(pos.x(), pos.y(), 0.0)) {
			return false;
		}

		double rx = pos.x() - targetX;
		double ry = pos.y() - targetY;
		double rz = pos.z() - targetZ;
		double centerDist = Math.sqrt(rx * rx + ry * ry + rz * rz);
		if (centerDist < minApproachDist) {
			minApproachDist = centerDist;
		}

		// Check genuine geometric CPA crossing: let 5.0m proximity fuse detonate first; only manually
		// command detonation on a confirmed 5.5m - 17m near-miss that is actively receding past CPA
		double rvx = groundVel.x() - targetVx;
		double rvy = groundVel.y() - targetVy;
		double rvz = groundVel.z();
		double closingDot = rx * rvx + ry * rvy + rz * rvz;

		boolean recedingAfterClosePass = centerDist < 24.0
				&& closingDot > 3.5
				&& minApproachDist < 17.5
				&& centerDist > minApproachDist + 1.4;
		prevCenterDist = centerDist;

		if (!recedingAfterClosePass) {
			return false;
		}

		double cosP = Math.cos(pose.pitch());
		double bowX = pos.x() + Math.sin(pose.heading()) * cosP * 2.5;
		double bowY = pos.y() + Math.cos(pose.heading()) * cosP * 2.5;
		double bowZ = pos.z() + Math.sin(pose.pitch()) * 2.5;
		double hullEst = Hydrogen4Math.approxHullDistance(bowX, bowY, bowZ, targetX, targetY, targetZ,
				targetHeading);
		return hullEst < 18.0 || minApproachDist < 15.5;
	}

	private double applyIslandAvoidance(Vec3 pos, double currentHeading, double desiredBearing) {
		if (terrain == null) {
			return desiredBearing;
		}
		// Check if straight ahead or along immediate heading hits shallow rock/island (floor > -16m)
		boolean blocked = false;
		for (double d = 30.0; d <= 210.0; d += 30.0) {
			double fDes = terrain.elevationAt(pos.x() + Math.sin(desiredBearing) * d,
					pos.y() + Math.cos(desiredBearing) * d);
			if (fDes > -16.0) {
				blocked = true;
				break;
			}
		}
		if (!blocked) {
			return desiredBearing;
		}

		double best = desiredBearing;
		double bestScore = Double.NEGATIVE_INFINITY;
		for (int deg = 20; deg <= 150; deg += 15) {
			for (int sign : new int[] {1, -1}) {
				double cand = Hydrogen4Math.normalizeAngle(desiredBearing + sign * Math.toRadians(deg));
				boolean clear = true;
				double worstF = -500.0;
				for (double d = 30.0; d <= 230.0; d += 30.0) {
					double f = terrain.elevationAt(pos.x() + Math.sin(cand) * d, pos.y() + Math.cos(cand) * d);
					if (f > worstF) {
						worstF = f;
					}
					if (f > -17.0) {
						clear = false;
						break;
					}
				}
				if (clear) {
					double score = Math.cos(Hydrogen4Math.angleDiff(cand, desiredBearing)) * 3.0
							+ Math.cos(Hydrogen4Math.angleDiff(cand, currentHeading)) * 0.6
							+ Math.min(-worstF, 120.0) * 0.01;
					if (score > bestScore) {
						bestScore = score;
						best = cand;
					}
				}
			}
		}
		return best;
	}

	/**
	 * Computes minimum climb pitch angle required to smoothly clear rising ridges/seabed along both
	 * current heading and intended ground course without diving into seamounts at transit distance.
	 */
	private double applyTerrainDepthSafety(
		Vec3 pos, double heading, double desiredBearing, double desiredZ, double distToTarget) {
		if (terrain == null) {
			return -Math.PI;
		}
		double clearance = distToTarget < 110.0 ? 5.0 : (distToTarget < 320.0 ? 12.0 : 24.0);
		double minRequiredPitch = -Math.PI;
		double localReqZ = terrain.elevationAt(pos.x(), pos.y()) + clearance;
		if (localReqZ > pos.z()) {
			minRequiredPitch = Math.max(minRequiredPitch, Math.atan2(localReqZ - pos.z(), 35.0));
		}
		for (double brg : new double[] {heading, desiredBearing}) {
			double sinB = Math.sin(brg);
			double cosB = Math.cos(brg);
			for (double d = 25.0; d <= 300.0; d += 25.0) {
				double reqZ = terrain.elevationAt(pos.x() + sinB * d, pos.y() + cosB * d) + clearance;
				double p = Math.atan2(reqZ - pos.z(), d);
				if (p > minRequiredPitch) {
					minRequiredPitch = p;
				}
			}
		}
		return minRequiredPitch;
	}
}
