from fsd_interop.reward_templates import RewardContext, RewardWeights, compute_seed_reward


def test_seed_reward_penalizes_collision_and_low_ttc():
    context = RewardContext(
        progress_delta_m=1.5,
        collided=True,
        min_ttc_s=1.0,
        lane_departure=False,
        speed_limit_violation_mps=0.0,
        jerk_mps3=0.2,
    )

    breakdown = compute_seed_reward(context)

    assert breakdown.terms["progress"] > 0.0
    assert breakdown.terms["collision"] < 0.0
    assert breakdown.terms["ttc"] < 0.0


def test_seed_reward_respects_custom_weights():
    context = RewardContext(
        progress_delta_m=2.0,
        collided=False,
        min_ttc_s=5.0,
        lane_departure=True,
        speed_limit_violation_mps=1.0,
        jerk_mps3=1.5,
    )
    weights = RewardWeights(progress=2.0, legality=-3.0, comfort=-1.0)

    breakdown = compute_seed_reward(context, weights=weights)

    assert breakdown.terms["progress"] == 4.0
    assert breakdown.terms["legality"] == -6.0
    assert breakdown.terms["comfort"] == -1.5
