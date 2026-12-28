set_device GW2A-LV18PG256C8/I7 -device_version C
add_file carrier_fast_top.v
add_file dock_pll216.v
add_file dock_pll54.v
add_file fire_tile.v
add_file gfx_bench.v
add_file link_bringup_filtered.v
add_file link_reply_raw.v
add_file raster2d.v
add_file reply_clock_filter.v
add_file request_capture_fifo.v
add_file triangle_batch.v
add_file triangle_coverage_pipeline.v
add_file triangle_depth.v
add_file triangle_fragment.v
add_file triangle_tile_vendor.v
add_file strip_pipe.v
add_file floor_div.v
add_file strip_store.v
add_file strip_list.v
add_file link_strip_feed.v
add_file fast.cst
add_file all_scenes.sdc
set_option -top_module carrier_fast_top -output_base_name fast -use_sspi_as_gpio 1
set_option -route_option 2
set_option -place_option 1
set_option -user_code 00006591
run all
