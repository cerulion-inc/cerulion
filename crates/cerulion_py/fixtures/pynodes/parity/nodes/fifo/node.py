import os

import cerulion
from cerulion.msgs import Sample

CASE = os.environ.get("CERULION_PYNODE_CASE", "")


@cerulion.node(trigger="inp")
class Fifo:
    inp = cerulion.input(Sample, consume="fifo")
    out = cerulion.output(Sample)

    def tick(self):
        if CASE == "publish_nested_retry_in_except":
            try:
                self.publish("out", {"value": 9, "inner": {}})
            except cerulion.EncodeError:
                self.publish("out", {"value": 9, "inner": {"x": 3}})
                return
            raise RuntimeError("expected EncodeError on missing nested field")
        self.out.value = self.inp.value
