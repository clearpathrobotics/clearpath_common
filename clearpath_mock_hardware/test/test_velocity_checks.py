# Software License Agreement (BSD)
#
# Copyright 2026 Clearpath Robotics, Inc.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
# * Redistributions of source code must retain the above copyright notice,
#   this list of conditions and the following disclaimer.
# * Redistributions in binary form must reproduce the above copyright notice,
#   this list of conditions and the following disclaimer in the documentation
#   and/or other materials provided with the distribution.
# * Neither the name of the copyright holder nor the names of its contributors
#   may be used to endorse or promote products derived from this software
#   without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

# Redistribution and use in source and binary forms, with or without
# modification, is not permitted without the express permission
# of Clearpath Robotics.

from collections import deque

import pytest

from velocity_checks import VelocityProbe


@pytest.mark.parametrize('rate', [20, 50])
def test_settled_uses_sustained_duration(rate):
    probe = object.__new__(VelocityProbe)
    target = (0.5, 0.0, 0.0)
    probe.samples = deque((index / rate, target) for index in range(rate + 1))

    assert probe.settled(target, 0.0)
    assert not probe.settled(target, 0.8)

    probe.samples[-2] = (probe.samples[-2][0], (1.0, 0.0, 0.0))
    assert not probe.settled(target, 0.0)

    probe.samples.extend((1 + index / rate, target) for index in range(1, rate + 1))
    assert probe.settled(target, 0.0)


def test_settled_requires_five_samples():
    probe = object.__new__(VelocityProbe)
    target = (0.0, 0.0, 0.0)
    probe.samples = deque((index * 0.2, target) for index in range(4))

    assert not probe.settled(target, 0.0)
