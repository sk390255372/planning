# -*- coding: utf-8 -*-
"""Services: the按钮's behaviour, with no Qt in sight.

Each function here is what one toolbar button does. The UI layer only decides
where to put the text and when to ask "are you sure" -- which is what makes the
behaviour testable headlessly, and what keeps the same code usable from a future
``qgis_process`` provider or a script.
"""
