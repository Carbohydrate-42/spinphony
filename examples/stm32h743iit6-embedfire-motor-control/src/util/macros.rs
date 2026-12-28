/// Allocate an object in a `StaticCell` and return a `'static` reference.
#[macro_export]
macro_rules! mk_static {
	($t:ty,$val:expr) => {{
		static STATIC_CELL: static_cell::StaticCell<$t> = static_cell::StaticCell::new();
		#[deny(unused_attributes)]
		let x = STATIC_CELL.uninit().write(($val));
		x
	}};
}


