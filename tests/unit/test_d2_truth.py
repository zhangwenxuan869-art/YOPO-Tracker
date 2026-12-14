from coop.truth import bracket

def test_teleport_truth_never_fabricates_cross_epoch_intermediate():
    t=[900,990,1010,1100]
    assert bracket(t,1000,[1000])[1]=="cross_reset_truth"
    assert bracket(t,990,[1000])[0]==(1,1,0.)
    assert bracket(t,1050,[1000])[0][:2]==(2,3)
    assert bracket(t,800,[1000])[1]=="outside_truth_range"
