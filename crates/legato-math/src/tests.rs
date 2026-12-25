// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

use crate::*;

fn near(a: &Mat3, b: &Mat3) -> bool {
    (0..3).all(|r| (0..3).all(|c| (a[r][c] - b[r][c]).abs() < 1e-9))
}

fn about_z(angle: f64) -> Mat3 {
    let (s, c) = angle.sin_cos();
    [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
}

#[test]
fn an_affine_s_inverse_undoes_it_and_one_that_flattens_space_or_is_not_finite_has_none() {
    let a =
        Affine { m: mat_mul(&about_z(0.7), &[[2.0, 0.0, 0.0], [0.0, 3.0, 0.0], [0.0, 0.0, 0.5]]), t: [1.0, -4.0, 9.0] };
    let undone = a.inverse().unwrap().then_after(&a);
    assert!(near(&undone.m, &IDENTITY3) && undone.t.iter().all(|v| v.abs() < 1e-9));
    assert!(Affine { m: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 0.0]], t: [0.0; 3] }.inverse().is_none());
    assert!(Affine { m: [[f64::NAN, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], t: [0.0; 3] }.inverse().is_none());
}

#[test]
fn a_symmetric_matrix_s_eigenvalues_come_largest_first_each_with_its_unit_eigenvector() {
    let m = [[4.0, 1.0, 0.0], [1.0, 3.0, 0.0], [0.0, 0.0, 9.0]];
    let (values, vectors) = symmetric_eigen(&m);
    assert!(values[0] >= values[1] && values[1] >= values[2]);
    for (value, vector) in values.iter().zip(vectors) {
        assert!((norm(vector) - 1.0).abs() < 1e-9);
        assert!(norm(sub(mat_vec(&m, vector), scale(vector, *value))) < 1e-9);
    }
}

#[test]
fn the_largest_eigenvalue_in_closed_form_is_the_solver_s_first_where_two_are_equal_and_where_all_are() {
    let turned = |scale: [f64; 3]| {
        let turn = mat_mul(&about_z(0.7), &transpose(&[[1.0, 0.0, 0.0], [0.0, 0.6, -0.8], [0.0, 0.8, 0.6]]));
        mat_mul(
            &mat_mul(&turn, &std::array::from_fn(|r| std::array::from_fn(|c| if r == c { scale[r] } else { 0.0 }))),
            &transpose(&turn),
        )
    };
    for scale in
        [[3.0, 1.0, 0.2], [2.0, 2.0, 1e-3], [2.0, 1e-3, 1e-3], [1.5, 1.5, 1.5], [0.0, 0.0, 0.0], [-1.0, -2.0, -3.0]]
    {
        let m = turned(scale);
        assert!((largest_eigenvalue(&m) - symmetric_eigen(&m).0[0]).abs() < 1e-7, "{scale:?}");
    }
}

#[test]
fn a_turn_times_a_scale_gives_its_turn_w_first_and_never_negative_a_mirror_counting_as_its_first_axis_s_scale() {
    let turn = about_z(2.5);
    let scaled = mat_mul(&turn, &[[2.0, 0.0, 0.0], [0.0, 0.5, 0.0], [0.0, 0.0, 3.0]]);
    let q = from_matrix(&scaled);
    assert!(q[0] >= 0.0 && near(&to_matrix(q), &turn));
    let mirrored = mat_mul(&turn, &[[-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
    assert!(near(&to_matrix(from_matrix(&mirrored)), &turn));
}

#[test]
fn the_nearest_turn_of_a_sheared_matrix_is_a_turn_of_a_turn_itself_of_a_flattened_one_completed_and_of_nothing_none() {
    let turn = about_z(0.4);
    assert!(near(&nearest(&turn).unwrap(), &turn));
    let sheared = mat_mul(&turn, &[[1.0, 0.3, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
    let r = nearest(&sheared).unwrap();
    assert!(near(&mat_mul(&r, &transpose(&r)), &IDENTITY3));
    assert!((dot(r[0], cross(r[1], r[2])) - 1.0).abs() < 1e-9);
    assert!(nearest(&[[1.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]).is_some());
    assert!(nearest(&[[0.0; 3]; 3]).is_none());
}

#[test]
fn a_fit_turns_each_point_onto_its_pair_and_pairs_with_no_direction_give_none() {
    let turn = about_z(1.1);
    let from = [[1.0, 0.0, 0.0], [0.0, 2.0, 0.0], [0.0, 0.0, 1.0]];
    let to: Vec<Vec3> = from.iter().map(|p| mat_vec(&turn, *p)).collect();
    assert!(near(&fitted(&from, &to).unwrap(), &turn));
    assert!(fitted(&[[0.0; 3]], &[[1.0, 0.0, 0.0]]).is_none());
}

#[test]
fn the_nearest_point_of_a_triangle_is_a_corner_a_point_of_an_edge_or_one_inside_with_its_weights() {
    let t = [[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 2.0, 0.0]];
    assert_eq!(closest([-1.0, -1.0, 5.0], t), ([0.0, 0.0, 0.0], [1.0, 0.0, 0.0]));
    assert_eq!(closest([1.0, -3.0, 0.0], t), ([1.0, 0.0, 0.0], [0.5, 0.5, 0.0]));
    let (at, w) = closest([0.5, 0.5, 4.0], t);
    assert_eq!(at, [0.5, 0.5, 0.0]);
    assert!((w.iter().sum::<f64>() - 1.0).abs() < 1e-12 && (w[1] - 0.25).abs() < 1e-12);
}

#[test]
fn turning_is_the_matrix_of_the_least_turn_between_two_directions_opposite_ones_too() {
    let a = unit([0.3, -0.8, 0.5]).unwrap();
    let across = unit(cross(a, [1.0, 0.0, 0.0])).unwrap();
    for angle in [0.0, 1e-7, 0.4, 2.0, 3.1, std::f64::consts::PI] {
        let b = add(scale(a, f64::cos(angle)), scale(across, f64::sin(angle)));
        assert!(near(&turning(a, b), &to_matrix(between(a, b))), "{angle}");
    }
}

#[test]
fn points_equal_exactly_share_a_key_and_a_negative_zero_is_a_zero() {
    assert_eq!(point_key([0.0, -0.0, 1.5]), point_key([-0.0, 0.0, 1.5]));
    assert_eq!(single::point_key([0.0, -0.0, 1.5]), single::point_key([-0.0, 0.0, 1.5]));
    assert_ne!(point_key([0.0, 0.0, 1.5]), point_key([0.0, 0.0, 1.5 + f64::EPSILON * 2.0]));
    assert_ne!(single::point_key([1.0, 2.0, 3.0]), single::point_key([1.0, 3.0, 2.0]));
}
