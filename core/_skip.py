# -*- coding: utf-8 -*-
"""SkipTest -- raised by a test that cannot run here (no QGIS, no DLL yet).

WHY IT LIVES IN core/ AND NOT IN tools/
---------------------------------------
The first version put it in tools/skip.py and the runner imported it as ``skip``
while the tests imported it as ``tools.skip``. Both names resolve to the same
file, so Python created TWO module objects and therefore TWO SkipTest classes --
and ``except SkipTest`` silently stopped catching, which turned "skipped" into
"import failed". A shared class has to be imported from one name, inside a real
package, which is what this is.
"""


class SkipTest(Exception):
    """Marks a test as not applicable in this interpreter."""
