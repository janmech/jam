{
    "patcher": {
        "fileversion": 1,
        "appversion": {
            "major": 9,
            "minor": 2,
            "revision": 2,
            "architecture": "x64",
            "modernui": 1
        },
        "classnamespace": "box",
        "openrect": [ 549.0, 163.0, 666.85546875, 279.8515625 ],
        "openrectmode": 0,
        "openinpresentation": 1,
        "lefttoolbarpinned": 2,
        "toptoolbarpinned": 2,
        "righttoolbarpinned": 2,
        "bottomtoolbarpinned": 2,
        "toolbars_unpinned_last_save": 15,
        "devicewidth": 666.85546875,
        "title": "jam Overview",
        "boxes": [
            {
                "box": {
                    "border": 0,
                    "fontface": 0,
                    "fontname": "Lato Light",
                    "fontsize": 12.0,
                    "id": "obj-8",
                    "linkbold": 1,
                    "linkcolor": [ 0.85, 0.85, 0.85, 1.0 ],
                    "maxclass": "markup",
                    "numinlets": 1,
                    "numoutlets": 1,
                    "outlettype": [ "" ],
                    "patching_rect": [ 512.0, 126.0, 33.0, 19.0 ],
                    "presentation": 1,
                    "presentation_rect": [ 490.0, 174.0, 25.0, 18.0 ],
                    "saved_attribute_attributes": {
                        "linkcolor": {
                            "expression": "themecolor.live_control_fg_off"
                        },
                        "textcolor": {
                            "expression": "themecolor.live_control_fg"
                        }
                    },
                    "text": "<a href=\"jam.opendmxusb~\">help</a>",
                    "textcolor": [ 0.85, 0.85, 0.85, 1.0 ]
                }
            },
            {
                "box": {
                    "border": 0,
                    "fontface": 0,
                    "fontname": "Lato Light",
                    "fontsize": 12.0,
                    "id": "obj-9",
                    "linkbold": 1,
                    "linkcolor": [ 0.85, 0.85, 0.85, 1.0 ],
                    "maxclass": "markup",
                    "numinlets": 1,
                    "numoutlets": 1,
                    "outlettype": [ "" ],
                    "patching_rect": [ 555.0, 126.0, 55.0, 20.0 ],
                    "presentation": 1,
                    "presentation_rect": [ 519.0, 174.0, 53.0, 17.0 ],
                    "saved_attribute_attributes": {
                        "linkcolor": {
                            "expression": "themecolor.live_control_fg_off"
                        },
                        "textcolor": {
                            "expression": "themecolor.live_control_fg"
                        }
                    },
                    "text": "<a href=\"jam.opendmxusb~.maxref.xml\">reference</a>",
                    "textcolor": [ 0.85, 0.85, 0.85, 1.0 ]
                }
            },
            {
                "box": {
                    "border": 0,
                    "fontface": 0,
                    "fontname": "Lato Light",
                    "fontsize": 12.0,
                    "id": "obj-10",
                    "linkbold": 1,
                    "linkcolor": [ 0.85, 0.85, 0.85, 1.0 ],
                    "maxclass": "markup",
                    "numinlets": 1,
                    "numoutlets": 1,
                    "outlettype": [ "" ],
                    "patching_rect": [ 377.0, 126.0, 33.0, 19.0 ],
                    "presentation": 1,
                    "presentation_rect": [ 376.0, 174.0, 30.0, 18.0 ],
                    "saved_attribute_attributes": {
                        "linkcolor": {
                            "expression": "themecolor.live_control_fg_off"
                        },
                        "textcolor": {
                            "expression": "themecolor.live_control_fg"
                        }
                    },
                    "text": "<a href=\"jam.opendmxusb\">help</a>",
                    "textcolor": [ 0.85, 0.85, 0.85, 1.0 ]
                }
            },
            {
                "box": {
                    "border": 0,
                    "fontface": 0,
                    "fontname": "Lato Light",
                    "fontsize": 12.0,
                    "id": "obj-11",
                    "linkbold": 1,
                    "linkcolor": [ 0.85, 0.85, 0.85, 1.0 ],
                    "maxclass": "markup",
                    "numinlets": 1,
                    "numoutlets": 1,
                    "outlettype": [ "" ],
                    "patching_rect": [ 413.0, 126.0, 55.0, 20.0 ],
                    "presentation": 1,
                    "presentation_rect": [ 405.0, 174.0, 53.0, 17.0 ],
                    "saved_attribute_attributes": {
                        "linkcolor": {
                            "expression": "themecolor.live_control_fg_off"
                        },
                        "textcolor": {
                            "expression": "themecolor.live_control_fg"
                        }
                    },
                    "text": "<a href=\"jam.opendmxusb.maxref.xml\">reference</a>",
                    "textcolor": [ 0.85, 0.85, 0.85, 1.0 ]
                }
            },
            {
                "box": {
                    "id": "obj-12",
                    "maxclass": "newobj",
                    "numinlets": 1,
                    "numoutlets": 3,
                    "outlettype": [ "int", "", "anything" ],
                    "patching_rect": [ 546.0, 92.0, 160.0, 22.0 ],
                    "presentation": 1,
                    "presentation_rect": [ 490.0, 147.0, 107.0, 22.0 ],
                    "text": "jam.opendmxusb~"
                }
            },
            {
                "box": {
                    "id": "obj-17",
                    "maxclass": "newobj",
                    "numinlets": 1,
                    "numoutlets": 3,
                    "outlettype": [ "int", "", "" ],
                    "patching_rect": [ 374.0, 92.0, 153.0, 22.0 ],
                    "presentation": 1,
                    "presentation_rect": [ 374.0, 147.0, 100.0, 22.0 ],
                    "text": "jam.opendmxusb"
                }
            },
            {
                "box": {
                    "fontname": "Lato Light",
                    "fontsize": 14.0,
                    "id": "obj-21",
                    "maxclass": "comment",
                    "numinlets": 1,
                    "numoutlets": 0,
                    "patching_rect": [ 39.0, 80.0, 174.0, 23.0 ],
                    "presentation": 1,
                    "presentation_rect": [ 370.0, 118.0, 174.0, 23.0 ],
                    "text": "ENTTEC DMX USB Pro"
                }
            },
            {
                "box": {
                    "hidden": 1,
                    "id": "obj-42",
                    "linecount": 2,
                    "maxclass": "message",
                    "numinlets": 2,
                    "numoutlets": 1,
                    "outlettype": [ "" ],
                    "patching_rect": [ 317.0, 249.5, 105.0, 35.0 ],
                    "text": ";\rmax opendoc $1"
                }
            },
            {
                "box": {
                    "border": 0,
                    "fontface": 0,
                    "fontname": "Lato Light",
                    "fontsize": 12.0,
                    "id": "obj-27",
                    "linkbold": 1,
                    "linkcolor": [ 0.85, 0.85, 0.85, 1.0 ],
                    "maxclass": "markup",
                    "numinlets": 1,
                    "numoutlets": 1,
                    "outlettype": [ "" ],
                    "patching_rect": [ 159.0, 135.0, 33.0, 19.0 ],
                    "presentation": 1,
                    "presentation_rect": [ 202.0, 174.0, 25.0, 18.0 ],
                    "saved_attribute_attributes": {
                        "linkcolor": {
                            "expression": "themecolor.live_control_fg_off"
                        },
                        "textcolor": {
                            "expression": "themecolor.live_control_fg"
                        }
                    },
                    "text": "<a href=\"jam.dmxusbpro~\">help</a>",
                    "textcolor": [ 0.85, 0.85, 0.85, 1.0 ]
                }
            },
            {
                "box": {
                    "border": 0,
                    "fontface": 0,
                    "fontname": "Lato Light",
                    "fontsize": 12.0,
                    "id": "obj-28",
                    "linkbold": 1,
                    "linkcolor": [ 0.85, 0.85, 0.85, 1.0 ],
                    "maxclass": "markup",
                    "numinlets": 1,
                    "numoutlets": 1,
                    "outlettype": [ "" ],
                    "patching_rect": [ 202.0, 134.5, 55.0, 20.0 ],
                    "presentation": 1,
                    "presentation_rect": [ 231.0, 174.0, 53.0, 17.0 ],
                    "saved_attribute_attributes": {
                        "linkcolor": {
                            "expression": "themecolor.live_control_fg_off"
                        },
                        "textcolor": {
                            "expression": "themecolor.live_control_fg"
                        }
                    },
                    "text": "<a href=\"jam.dmxusbpro~.maxref.xml\">reference</a>",
                    "textcolor": [ 0.85, 0.85, 0.85, 1.0 ]
                }
            },
            {
                "box": {
                    "border": 0,
                    "fontface": 0,
                    "fontname": "Lato Light",
                    "fontsize": 12.0,
                    "id": "obj-15",
                    "linkbold": 1,
                    "linkcolor": [ 0.85, 0.85, 0.85, 1.0 ],
                    "maxclass": "markup",
                    "numinlets": 1,
                    "numoutlets": 1,
                    "outlettype": [ "" ],
                    "patching_rect": [ 24.0, 135.0, 33.0, 19.0 ],
                    "presentation": 1,
                    "presentation_rect": [ 88.0, 174.0, 30.0, 18.0 ],
                    "saved_attribute_attributes": {
                        "linkcolor": {
                            "expression": "themecolor.live_control_fg_off"
                        },
                        "textcolor": {
                            "expression": "themecolor.live_control_fg"
                        }
                    },
                    "text": "<a href=\"jam.dmxusbpro\">help</a>",
                    "textcolor": [ 0.85, 0.85, 0.85, 1.0 ]
                }
            },
            {
                "box": {
                    "border": 0,
                    "fontface": 0,
                    "fontname": "Lato Light",
                    "fontsize": 12.0,
                    "id": "obj-16",
                    "linkbold": 1,
                    "linkcolor": [ 0.85, 0.85, 0.85, 1.0 ],
                    "maxclass": "markup",
                    "numinlets": 1,
                    "numoutlets": 1,
                    "outlettype": [ "" ],
                    "patching_rect": [ 60.0, 134.5, 55.0, 20.0 ],
                    "presentation": 1,
                    "presentation_rect": [ 117.0, 174.0, 53.0, 17.0 ],
                    "saved_attribute_attributes": {
                        "linkcolor": {
                            "expression": "themecolor.live_control_fg_off"
                        },
                        "textcolor": {
                            "expression": "themecolor.live_control_fg"
                        }
                    },
                    "text": "<a href=\"jam.dmxusbpro.maxref.xml\">reference</a>",
                    "textcolor": [ 0.85, 0.85, 0.85, 1.0 ]
                }
            },
            {
                "box": {
                    "id": "obj-7",
                    "maxclass": "newobj",
                    "numinlets": 1,
                    "numoutlets": 4,
                    "outlettype": [ "list", "int", "", "anything" ],
                    "patching_rect": [ 159.0, 105.0, 98.0, 22.0 ],
                    "presentation": 1,
                    "presentation_rect": [ 202.0, 147.0, 98.0, 22.0 ],
                    "text": "jam.dmxusbpro~"
                }
            },
            {
                "box": {
                    "id": "obj-5",
                    "maxclass": "newobj",
                    "numinlets": 1,
                    "numoutlets": 4,
                    "outlettype": [ "list", "int", "", "" ],
                    "patching_rect": [ 24.0, 105.0, 91.0, 22.0 ],
                    "presentation": 1,
                    "presentation_rect": [ 86.0, 147.0, 91.0, 22.0 ],
                    "text": "jam.dmxusbpro"
                }
            },
            {
                "box": {
                    "hidden": 1,
                    "id": "obj-4",
                    "linecount": 2,
                    "maxclass": "message",
                    "numinlets": 2,
                    "numoutlets": 1,
                    "outlettype": [ "" ],
                    "patching_rect": [ 41.0, 579.0, 219.0, 35.0 ],
                    "text": ";\rmax opendoc 01_jam_topic.maxvig.xml"
                }
            },
            {
                "box": {
                    "border": 0,
                    "fontface": 0,
                    "fontname": "Lato Light",
                    "fontsize": 13.0,
                    "id": "obj-29",
                    "linkbold": 1,
                    "linkcolor": [ 0.85, 0.85, 0.85, 1.0 ],
                    "maxclass": "markup",
                    "numinlets": 1,
                    "numoutlets": 1,
                    "outlettype": [ "" ],
                    "patching_rect": [ 324.0, 575.0, 262.0, 39.0 ],
                    "presentation": 1,
                    "presentation_rect": [ 16.5, 229.0, 305.0, 22.0 ],
                    "saved_attribute_attributes": {
                        "linkcolor": {
                            "expression": "themecolor.live_control_fg"
                        },
                        "textcolor": {
                            "expression": "themecolor.live_control_fg"
                        }
                    },
                    "text": "Project on GitHub <a href=\"https://github.com/janmech/jam\">https://github.com/janmech/jam</a>",
                    "textcolor": [ 0.85, 0.85, 0.85, 1.0 ]
                }
            },
            {
                "box": {
                    "border": 0,
                    "fontface": 0,
                    "fontname": "Lato Light",
                    "fontsize": 13.0,
                    "id": "obj-25",
                    "linkbold": 1,
                    "linkcolor": [ 0.85, 0.85, 0.85, 1.0 ],
                    "maxclass": "markup",
                    "numinlets": 1,
                    "numoutlets": 1,
                    "outlettype": [ "" ],
                    "patching_rect": [ 366.0, 628.0, 267.0, 34.0 ],
                    "presentation": 1,
                    "presentation_rect": [ 349.5, 229.0, 290.0, 22.0 ],
                    "saved_attribute_attributes": {
                        "linkcolor": {
                            "expression": "themecolor.live_control_fg"
                        },
                        "textcolor": {
                            "expression": "themecolor.live_control_fg"
                        }
                    },
                    "text": "created by <a href=\"https://janmech.net\">Jan Mech</a> © 2026 The MIT Lisense",
                    "textcolor": [ 0.85, 0.85, 0.85, 1.0 ]
                }
            },
            {
                "box": {
                    "autofit": 1,
                    "forceaspect": 1,
                    "id": "obj-19",
                    "maxclass": "fpic",
                    "numinlets": 1,
                    "numoutlets": 1,
                    "outlettype": [ "jit_matrix" ],
                    "patching_rect": [ 769.0, 312.0, 100.0, 100.0 ],
                    "pic": "Macintosh HD:/Users/janmech/Documents/Workspace/Xcode/jam/icon.png",
                    "presentation": 1,
                    "presentation_rect": [ 15.0, 26.0, 58.0, 58.0 ]
                }
            },
            {
                "box": {
                    "id": "obj-18",
                    "maxclass": "newobj",
                    "numinlets": 1,
                    "numoutlets": 1,
                    "outlettype": [ "" ],
                    "patching_rect": [ 24.0, 222.0, 79.0, 22.0 ],
                    "text": "prepend help"
                }
            },
            {
                "box": {
                    "fontname": "Lato Light",
                    "fontsize": 14.0,
                    "id": "obj-13",
                    "maxclass": "comment",
                    "numinlets": 1,
                    "numoutlets": 0,
                    "patching_rect": [ 24.0, 65.0, 174.0, 23.0 ],
                    "presentation": 1,
                    "presentation_rect": [ 82.0, 118.0, 174.0, 23.0 ],
                    "text": "ENTTEC DMX USB Pro"
                }
            },
            {
                "box": {
                    "border": 0,
                    "fontface": 0,
                    "fontname": "Lato Light",
                    "fontsize": 16.0,
                    "id": "obj-1",
                    "linkcolor": [ 0.85, 0.85, 0.85, 1.0 ],
                    "linkunderline": 0,
                    "maxclass": "markup",
                    "numinlets": 1,
                    "numoutlets": 1,
                    "outlettype": [ "" ],
                    "patching_rect": [ 27.0, 12.0, 712.0, 47.0 ],
                    "presentation": 1,
                    "presentation_rect": [ 82.0, 26.0, 556.0, 73.0 ],
                    "saved_attribute_attributes": {
                        "linkcolor": {
                            "expression": "themecolor.live_control_fg"
                        },
                        "textcolor": {
                            "expression": "themecolor.live_control_fg"
                        }
                    },
                    "text": "The jam package is a collections of externals for working with DMX light fixures via an ENTTEC DMX USB Pro or ENTTEC Open DMX USB interface.",
                    "textcolor": [ 0.85, 0.85, 0.85, 1.0 ]
                }
            },
            {
                "box": {
                    "hidden": 1,
                    "id": "obj-6",
                    "maxclass": "newobj",
                    "numinlets": 1,
                    "numoutlets": 1,
                    "outlettype": [ "" ],
                    "patching_rect": [ 24.0, 256.0, 53.0, 22.0 ],
                    "text": "pcontrol"
                }
            },
            {
                "box": {
                    "fontname": "Arial",
                    "fontsize": 13.0,
                    "hidden": 1,
                    "id": "obj-26",
                    "linecount": 2,
                    "maxclass": "message",
                    "numinlets": 2,
                    "numoutlets": 1,
                    "outlettype": [ "" ],
                    "patching_rect": [ 324.0, 691.0, 139.0, 38.0 ],
                    "text": ";\rmax launchbrowser $1"
                }
            },
            {
                "box": {
                    "fontname": "Lato Light",
                    "fontsize": 13.0,
                    "id": "obj-20",
                    "maxclass": "comment",
                    "numinlets": 1,
                    "numoutlets": 0,
                    "patching_rect": [ 331.0, 539.0, 219.0, 22.0 ],
                    "presentation": 1,
                    "presentation_rect": [ 614.5, 225.0, 37.0, 22.0 ],
                    "text": "v.2.0",
                    "textcolor": [ 0.426676, 0.426663, 0.42667, 1.0 ]
                }
            }
        ],
        "lines": [
            {
                "patchline": {
                    "destination": [ "obj-18", 0 ],
                    "source": [ "obj-10", 0 ]
                }
            },
            {
                "patchline": {
                    "destination": [ "obj-42", 0 ],
                    "source": [ "obj-11", 0 ]
                }
            },
            {
                "patchline": {
                    "destination": [ "obj-18", 0 ],
                    "source": [ "obj-15", 0 ]
                }
            },
            {
                "patchline": {
                    "destination": [ "obj-42", 0 ],
                    "source": [ "obj-16", 0 ]
                }
            },
            {
                "patchline": {
                    "destination": [ "obj-6", 0 ],
                    "source": [ "obj-18", 0 ]
                }
            },
            {
                "patchline": {
                    "destination": [ "obj-26", 0 ],
                    "source": [ "obj-25", 0 ]
                }
            },
            {
                "patchline": {
                    "destination": [ "obj-18", 0 ],
                    "source": [ "obj-27", 0 ]
                }
            },
            {
                "patchline": {
                    "destination": [ "obj-42", 0 ],
                    "source": [ "obj-28", 0 ]
                }
            },
            {
                "patchline": {
                    "destination": [ "obj-26", 0 ],
                    "source": [ "obj-29", 0 ]
                }
            },
            {
                "patchline": {
                    "destination": [ "obj-18", 0 ],
                    "source": [ "obj-8", 0 ]
                }
            },
            {
                "patchline": {
                    "destination": [ "obj-42", 0 ],
                    "source": [ "obj-9", 0 ]
                }
            }
        ],
        "autosave": 0,
        "styles": [
            {
                "name": "AudioStatus_Menu",
                "default": {
                    "bgfillcolor": {
                        "angle": 270.0,
                        "autogradient": 0,
                        "color": [ 0.294118, 0.313726, 0.337255, 1 ],
                        "color1": [ 0.454902, 0.462745, 0.482353, 0.0 ],
                        "color2": [ 0.290196, 0.309804, 0.301961, 1.0 ],
                        "proportion": 0.39,
                        "type": "color"
                    }
                },
                "parentstyle": "",
                "multi": 0
            },
            {
                "name": "ksliderWhite",
                "default": {
                    "color": [ 1.0, 1.0, 1.0, 1.0 ]
                },
                "parentstyle": "",
                "multi": 0
            },
            {
                "name": "newobjBlue-1",
                "default": {
                    "accentcolor": [ 0.317647, 0.654902, 0.976471, 1.0 ]
                },
                "parentstyle": "",
                "multi": 0
            },
            {
                "name": "newobjBrown-1",
                "default": {
                    "accentcolor": [ 0.654902, 0.572549, 0.376471, 1.0 ]
                },
                "parentstyle": "",
                "multi": 0
            },
            {
                "name": "newobjCyan-1",
                "default": {
                    "accentcolor": [ 0.029546, 0.773327, 0.821113, 1.0 ]
                },
                "parentstyle": "",
                "multi": 0
            },
            {
                "name": "newobjGreen-1",
                "default": {
                    "accentcolor": [ 0.0, 0.533333, 0.168627, 1.0 ]
                },
                "parentstyle": "",
                "multi": 0
            },
            {
                "name": "newobjYellow-1",
                "default": {
                    "accentcolor": [ 0.82517, 0.78181, 0.059545, 1.0 ],
                    "fontsize": [ 12.059008 ]
                },
                "parentstyle": "",
                "multi": 0
            },
            {
                "name": "numberGold-1",
                "default": {
                    "accentcolor": [ 0.764706, 0.592157, 0.101961, 1.0 ]
                },
                "parentstyle": "",
                "multi": 0
            },
            {
                "name": "rsliderGold",
                "default": {
                    "bgcolor": [ 0.764706, 0.592157, 0.101961, 1.0 ],
                    "color": [ 0.646639, 0.821777, 0.854593, 1.0 ]
                },
                "parentstyle": "",
                "multi": 0
            }
        ]
    }
}