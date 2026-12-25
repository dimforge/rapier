use crate::dynamics::RawRigidBodySet;
use crate::geometry::{
    RawColliderSet, RawColliderShapeCastHit, RawNarrowPhase, RawPointColliderProjection,
    RawRayColliderHit, RawRayColliderIntersection, RawShape,
};
use crate::math::{RawRotation, RawVector};
use crate::utils::{self, FlatHandle};
use rapier::geometry::DefaultBroadPhase;
use rapier::geometry::{Aabb, ColliderHandle, Ray};
use rapier::math::Pose;
use rapier::parry::query::{NonlinearRigidMotion, ShapeCastOptions, ShapeCastStatus};
use rapier::pipeline::{QueryFilter, QueryFilterFlags};
use rapier::prelude::FeatureId;
use wasm_bindgen::prelude::*;

#[wasm_bindgen]
pub struct RawBroadPhase(pub(crate) DefaultBroadPhase);

#[wasm_bindgen]
impl RawBroadPhase {
    #[wasm_bindgen(constructor)]
    pub fn new() -> Self {
        RawBroadPhase(DefaultBroadPhase::new())
    }

    pub fn castRay(
        &self,
        narrow_phase: &RawNarrowPhase,
        bodies: &RawRigidBodySet,
        colliders: &RawColliderSet,
        rayOrig: &RawVector,
        rayDir: &RawVector,
        maxToi: f32,
        solid: bool,
        filter_flags: u32,
        filter_groups: Option<u32>,
        filter_exclude_collider: Option<FlatHandle>,
        filter_exclude_rigid_body: Option<FlatHandle>,
        filter_predicate: &js_sys::Function,
    ) -> Option<RawRayColliderHit> {
        let (handle, timeOfImpact) = utils::with_filter(filter_predicate, |predicate| {
            let query_filter = QueryFilter {
                flags: QueryFilterFlags::from_bits(filter_flags)
                    .unwrap_or(QueryFilterFlags::empty()),
                groups: filter_groups.map(crate::geometry::unpack_interaction_groups),
                exclude_collider: filter_exclude_collider.map(crate::utils::collider_handle),
                exclude_rigid_body: filter_exclude_rigid_body.map(crate::utils::body_handle),
                predicate,
            };

            let query_pipeline = self.0.as_query_pipeline(
                narrow_phase.0.query_dispatcher(),
                &bodies.0,
                &colliders.0,
                query_filter,
            );

            let ray = Ray::new(rayOrig.0, rayDir.0);
            query_pipeline.cast_ray(&ray, maxToi, solid)
        })?;

        Some(RawRayColliderHit {
            handle,
            timeOfImpact,
        })
    }

    pub fn castRayAndGetNormal(
        &self,
        narrow_phase: &RawNarrowPhase,
        bodies: &RawRigidBodySet,
        colliders: &RawColliderSet,
        rayOrig: &RawVector,
        rayDir: &RawVector,
        maxToi: f32,
        solid: bool,
        filter_flags: u32,
        filter_groups: Option<u32>,
        filter_exclude_collider: Option<FlatHandle>,
        filter_exclude_rigid_body: Option<FlatHandle>,
        filter_predicate: &js_sys::Function,
    ) -> Option<RawRayColliderIntersection> {
        let (handle, inter) = utils::with_filter(filter_predicate, |predicate| {
            let query_filter = QueryFilter {
                flags: QueryFilterFlags::from_bits(filter_flags)
                    .unwrap_or(QueryFilterFlags::empty()),
                groups: filter_groups.map(crate::geometry::unpack_interaction_groups),
                exclude_collider: filter_exclude_collider.map(crate::utils::collider_handle),
                exclude_rigid_body: filter_exclude_rigid_body.map(crate::utils::body_handle),
                predicate,
            };

            let query_pipeline = self.0.as_query_pipeline(
                narrow_phase.0.query_dispatcher(),
                &bodies.0,
                &colliders.0,
                query_filter,
            );

            let ray = Ray::new(rayOrig.0, rayDir.0);
            query_pipeline.cast_ray_and_get_normal(&ray, maxToi, solid)
        })?;

        Some(RawRayColliderIntersection { handle, inter })
    }

    // The callback is of type (RawRayColliderIntersection) => bool
    pub fn intersectionsWithRay(
        &self,
        narrow_phase: &RawNarrowPhase,
        bodies: &RawRigidBodySet,
        colliders: &RawColliderSet,
        rayOrig: &RawVector,
        rayDir: &RawVector,
        maxToi: f32,
        solid: bool,
        callback: &js_sys::Function,
        filter_flags: u32,
        filter_groups: Option<u32>,
        filter_exclude_collider: Option<FlatHandle>,
        filter_exclude_rigid_body: Option<FlatHandle>,
        filter_predicate: &js_sys::Function,
    ) {
        utils::with_filter(filter_predicate, |predicate| {
            let query_filter = QueryFilter {
                flags: QueryFilterFlags::from_bits(filter_flags)
                    .unwrap_or(QueryFilterFlags::empty()),
                groups: filter_groups.map(crate::geometry::unpack_interaction_groups),
                exclude_collider: filter_exclude_collider.map(crate::utils::collider_handle),
                exclude_rigid_body: filter_exclude_rigid_body.map(crate::utils::body_handle),
                predicate,
            };

            let ray = Ray::new(rayOrig.0, rayDir.0);
            let rcallback = |handle, inter| {
                let result = RawRayColliderIntersection { handle, inter };
                match callback.call1(&JsValue::null(), &JsValue::from(result)) {
                    Err(_) => true,
                    Ok(val) => val.as_bool().unwrap_or(true),
                }
            };

            let query_pipeline = self.0.as_query_pipeline(
                narrow_phase.0.query_dispatcher(),
                &bodies.0,
                &colliders.0,
                query_filter,
            );

            for (handle, _, inter) in query_pipeline.intersect_ray(ray, maxToi, solid) {
                if !rcallback(handle, inter) {
                    break;
                }
            }
        });
    }

    pub fn intersectionWithShape(
        &self,
        narrow_phase: &RawNarrowPhase,
        bodies: &RawRigidBodySet,
        colliders: &RawColliderSet,
        shapePos: &RawVector,
        shapeRot: &RawRotation,
        shape: &RawShape,
        filter_flags: u32,
        filter_groups: Option<u32>,
        filter_exclude_collider: Option<FlatHandle>,
        filter_exclude_rigid_body: Option<FlatHandle>,
        filter_predicate: &js_sys::Function,
    ) -> Option<FlatHandle> {
        utils::with_filter(filter_predicate, |predicate| {
            let query_filter = QueryFilter {
                flags: QueryFilterFlags::from_bits(filter_flags)
                    .unwrap_or(QueryFilterFlags::empty()),
                groups: filter_groups.map(crate::geometry::unpack_interaction_groups),
                exclude_collider: filter_exclude_collider.map(crate::utils::collider_handle),
                exclude_rigid_body: filter_exclude_rigid_body.map(crate::utils::body_handle),
                predicate,
            };

            let query_pipeline = self.0.as_query_pipeline(
                narrow_phase.0.query_dispatcher(),
                &bodies.0,
                &colliders.0,
                query_filter,
            );

            let pos = Pose::from_parts(shapePos.0.into(), shapeRot.0);

            // TODO: take a callback as argument so we can yield all the intersecting shapes?
            for (handle, _) in query_pipeline.intersect_shape(pos, &*shape.0) {
                // Return the first intersection we find.
                return Some(utils::flat_handle(handle.0));
            }

            None
        })
    }

    pub fn projectPoint(
        &self,
        narrow_phase: &RawNarrowPhase,
        bodies: &RawRigidBodySet,
        colliders: &RawColliderSet,
        point: &RawVector,
        solid: bool,
        filter_flags: u32,
        filter_groups: Option<u32>,
        filter_exclude_collider: Option<FlatHandle>,
        filter_exclude_rigid_body: Option<FlatHandle>,
        filter_predicate: &js_sys::Function,
    ) -> Option<RawPointColliderProjection> {
        utils::with_filter(filter_predicate, |predicate| {
            let query_filter = QueryFilter {
                flags: QueryFilterFlags::from_bits(filter_flags)
                    .unwrap_or(QueryFilterFlags::empty()),
                groups: filter_groups.map(crate::geometry::unpack_interaction_groups),
                exclude_collider: filter_exclude_collider.map(crate::utils::collider_handle),
                exclude_rigid_body: filter_exclude_rigid_body.map(crate::utils::body_handle),
                predicate,
            };

            let query_pipeline = self.0.as_query_pipeline(
                narrow_phase.0.query_dispatcher(),
                &bodies.0,
                &colliders.0,
                query_filter,
            );

            query_pipeline
                .project_point(point.0, f32::MAX, solid)
                .map(|(handle, proj)| RawPointColliderProjection {
                    handle,
                    proj,
                    feature: FeatureId::Unknown,
                })
        })
    }

    pub fn projectPointAndGetFeature(
        &self,
        narrow_phase: &RawNarrowPhase,
        bodies: &RawRigidBodySet,
        colliders: &RawColliderSet,
        point: &RawVector,
        filter_flags: u32,
        filter_groups: Option<u32>,
        filter_exclude_collider: Option<FlatHandle>,
        filter_exclude_rigid_body: Option<FlatHandle>,
        filter_predicate: &js_sys::Function,
    ) -> Option<RawPointColliderProjection> {
        utils::with_filter(filter_predicate, |predicate| {
            let query_filter = QueryFilter {
                flags: QueryFilterFlags::from_bits(filter_flags)
                    .unwrap_or(QueryFilterFlags::empty()),
                groups: filter_groups.map(crate::geometry::unpack_interaction_groups),
                exclude_collider: filter_exclude_collider.map(crate::utils::collider_handle),
                exclude_rigid_body: filter_exclude_rigid_body.map(crate::utils::body_handle),
                predicate,
            };

            let query_pipeline = self.0.as_query_pipeline(
                narrow_phase.0.query_dispatcher(),
                &bodies.0,
                &colliders.0,
                query_filter,
            );

            query_pipeline
                .project_point_and_get_feature(point.0, f32::MAX)
                .map(|(handle, proj, feature)| RawPointColliderProjection {
                    handle,
                    proj,
                    feature,
                })
        })
    }

    // The callback is of type (u32) => bool
    pub fn intersectionsWithPoint(
        &self,
        narrow_phase: &RawNarrowPhase,
        bodies: &RawRigidBodySet,
        colliders: &RawColliderSet,
        point: &RawVector,
        callback: &js_sys::Function,
        filter_flags: u32,
        filter_groups: Option<u32>,
        filter_exclude_collider: Option<FlatHandle>,
        filter_exclude_rigid_body: Option<FlatHandle>,
        filter_predicate: &js_sys::Function,
    ) {
        utils::with_filter(filter_predicate, |predicate| {
            let query_filter = QueryFilter {
                flags: QueryFilterFlags::from_bits(filter_flags)
                    .unwrap_or(QueryFilterFlags::empty()),
                groups: filter_groups.map(crate::geometry::unpack_interaction_groups),
                exclude_collider: filter_exclude_collider.map(crate::utils::collider_handle),
                exclude_rigid_body: filter_exclude_rigid_body.map(crate::utils::body_handle),
                predicate,
            };

            let query_pipeline = self.0.as_query_pipeline(
                narrow_phase.0.query_dispatcher(),
                &bodies.0,
                &colliders.0,
                query_filter,
            );

            let rcallback = |handle: ColliderHandle| match callback.call1(
                &JsValue::null(),
                &JsValue::from(utils::flat_handle(handle.0)),
            ) {
                Err(_) => true,
                Ok(val) => val.as_bool().unwrap_or(true),
            };

            for (handle, _) in query_pipeline.intersect_point(point.0) {
                if !rcallback(handle) {
                    break;
                }
            }
        });
    }

    pub fn castShape(
        &self,
        narrow_phase: &RawNarrowPhase,
        bodies: &RawRigidBodySet,
        colliders: &RawColliderSet,
        shapePos: &RawVector,
        shapeRot: &RawRotation,
        shapeVel: &RawVector,
        shape: &RawShape,
        target_distance: f32,
        maxToi: f32,
        stop_at_penetration: bool,
        filter_flags: u32,
        filter_groups: Option<u32>,
        filter_exclude_collider: Option<FlatHandle>,
        filter_exclude_rigid_body: Option<FlatHandle>,
        filter_predicate: &js_sys::Function,
    ) -> Option<RawColliderShapeCastHit> {
        utils::with_filter(filter_predicate, |predicate| {
            let query_filter = QueryFilter {
                flags: QueryFilterFlags::from_bits(filter_flags)
                    .unwrap_or(QueryFilterFlags::empty()),
                groups: filter_groups.map(crate::geometry::unpack_interaction_groups),
                exclude_collider: filter_exclude_collider.map(crate::utils::collider_handle),
                exclude_rigid_body: filter_exclude_rigid_body.map(crate::utils::body_handle),
                predicate,
            };

            let query_pipeline = self.0.as_query_pipeline(
                narrow_phase.0.query_dispatcher(),
                &bodies.0,
                &colliders.0,
                query_filter,
            );

            let pos = Pose::from_parts(shapePos.0.into(), shapeRot.0);
            query_pipeline
                .cast_shape(
                    &pos,
                    shapeVel.0,
                    &*shape.0,
                    ShapeCastOptions {
                        max_time_of_impact: maxToi,
                        stop_at_penetration,
                        compute_impact_geometry_on_penetration: true,
                        target_distance,
                    },
                )
                .map(|(handle, hit)| RawColliderShapeCastHit { handle, hit })
        })
    }

    #[cfg(feature = "dim2")]
    pub fn castShapeNonlinear(
        &self,
        narrow_phase: &RawNarrowPhase,
        bodies: &RawRigidBodySet,
        colliders: &RawColliderSet,
        shapePos: &RawVector,
        shapeRot: &RawRotation,
        shapeLocalCenter: &RawVector,
        shapeLinvel: &RawVector,
        shapeAngvel: f32,
        shape: &RawShape,
        start_time: f32,
        maxToi: f32,
        stop_at_penetration: bool,
        filter_flags: u32,
        filter_groups: Option<u32>,
        filter_exclude_collider: Option<FlatHandle>,
        filter_exclude_rigid_body: Option<FlatHandle>,
        filter_predicate: &js_sys::Function,
    ) -> Option<RawColliderShapeCastHit> {
        let motion = NonlinearRigidMotion::new(
            Pose::from_parts(shapePos.0.into(), shapeRot.0),
            shapeLocalCenter.0,
            shapeLinvel.0,
            shapeAngvel,
        );
        self.do_cast_shape_nonlinear(
            narrow_phase,
            bodies,
            colliders,
            &motion,
            shape,
            start_time,
            maxToi,
            stop_at_penetration,
            filter_flags,
            filter_groups,
            filter_exclude_collider,
            filter_exclude_rigid_body,
            filter_predicate,
        )
    }

    #[cfg(feature = "dim3")]
    pub fn castShapeNonlinear(
        &self,
        narrow_phase: &RawNarrowPhase,
        bodies: &RawRigidBodySet,
        colliders: &RawColliderSet,
        shapePos: &RawVector,
        shapeRot: &RawRotation,
        shapeLocalCenter: &RawVector,
        shapeLinvel: &RawVector,
        shapeAngvel: &RawVector,
        shape: &RawShape,
        start_time: f32,
        maxToi: f32,
        stop_at_penetration: bool,
        filter_flags: u32,
        filter_groups: Option<u32>,
        filter_exclude_collider: Option<FlatHandle>,
        filter_exclude_rigid_body: Option<FlatHandle>,
        filter_predicate: &js_sys::Function,
    ) -> Option<RawColliderShapeCastHit> {
        let motion = NonlinearRigidMotion::new(
            Pose::from_parts(shapePos.0.into(), shapeRot.0),
            shapeLocalCenter.0,
            shapeLinvel.0,
            shapeAngvel.0,
        );
        self.do_cast_shape_nonlinear(
            narrow_phase,
            bodies,
            colliders,
            &motion,
            shape,
            start_time,
            maxToi,
            stop_at_penetration,
            filter_flags,
            filter_groups,
            filter_exclude_collider,
            filter_exclude_rigid_body,
            filter_predicate,
        )
    }

    // The callback has type (u32) => boolean
    pub fn intersectionsWithShape(
        &self,
        narrow_phase: &RawNarrowPhase,
        bodies: &RawRigidBodySet,
        colliders: &RawColliderSet,
        shapePos: &RawVector,
        shapeRot: &RawRotation,
        shape: &RawShape,
        callback: &js_sys::Function,
        filter_flags: u32,
        filter_groups: Option<u32>,
        filter_exclude_collider: Option<FlatHandle>,
        filter_exclude_rigid_body: Option<FlatHandle>,
        filter_predicate: &js_sys::Function,
    ) {
        utils::with_filter(filter_predicate, |predicate| {
            let query_filter = QueryFilter {
                flags: QueryFilterFlags::from_bits(filter_flags)
                    .unwrap_or(QueryFilterFlags::empty()),
                groups: filter_groups.map(crate::geometry::unpack_interaction_groups),
                exclude_collider: filter_exclude_collider.map(crate::utils::collider_handle),
                exclude_rigid_body: filter_exclude_rigid_body.map(crate::utils::body_handle),
                predicate,
            };

            let query_pipeline = self.0.as_query_pipeline(
                narrow_phase.0.query_dispatcher(),
                &bodies.0,
                &colliders.0,
                query_filter,
            );

            let rcallback = |handle: ColliderHandle| match callback.call1(
                &JsValue::null(),
                &JsValue::from(utils::flat_handle(handle.0)),
            ) {
                Err(_) => true,
                Ok(val) => val.as_bool().unwrap_or(true),
            };

            let pos = Pose::from_parts(shapePos.0.into(), shapeRot.0);
            for (handle, _) in query_pipeline.intersect_shape(pos, &*shape.0) {
                if !rcallback(handle) {
                    break;
                }
            }
        })
    }

    pub fn collidersWithAabbIntersectingAabb(
        &self,
        narrow_phase: &RawNarrowPhase,
        bodies: &RawRigidBodySet,
        colliders: &RawColliderSet,
        aabbCenter: &RawVector,
        aabbHalfExtents: &RawVector,
        callback: &js_sys::Function,
    ) {
        let rcallback = |handle: &ColliderHandle| match callback.call1(
            &JsValue::null(),
            &JsValue::from(utils::flat_handle(handle.0)),
        ) {
            Err(_) => true,
            Ok(val) => val.as_bool().unwrap_or(true),
        };

        let query_pipeline = self.0.as_query_pipeline(
            narrow_phase.0.query_dispatcher(),
            &bodies.0,
            &colliders.0,
            Default::default(),
        );

        let center = aabbCenter.0;
        let aabb = Aabb::new(center - aabbHalfExtents.0, center + aabbHalfExtents.0);

        for (handle, _) in query_pipeline.intersect_aabb_conservative(aabb) {
            if !rcallback(&handle) {
                break;
            }
        }
    }
}

impl RawBroadPhase {
    fn do_cast_shape_nonlinear(
        &self,
        narrow_phase: &RawNarrowPhase,
        bodies: &RawRigidBodySet,
        colliders: &RawColliderSet,
        motion: &NonlinearRigidMotion,
        shape: &RawShape,
        start_time: f32,
        maxToi: f32,
        stop_at_penetration: bool,
        filter_flags: u32,
        filter_groups: Option<u32>,
        filter_exclude_collider: Option<FlatHandle>,
        filter_exclude_rigid_body: Option<FlatHandle>,
        filter_predicate: &js_sys::Function,
    ) -> Option<RawColliderShapeCastHit> {
        utils::with_filter(filter_predicate, |predicate| {
            let query_filter = QueryFilter {
                flags: QueryFilterFlags::from_bits(filter_flags)
                    .unwrap_or(QueryFilterFlags::empty()),
                groups: filter_groups.map(crate::geometry::unpack_interaction_groups),
                exclude_collider: filter_exclude_collider.map(crate::utils::collider_handle),
                exclude_rigid_body: filter_exclude_rigid_body.map(crate::utils::body_handle),
                predicate,
            };

            let query_pipeline = self.0.as_query_pipeline(
                narrow_phase.0.query_dispatcher(),
                &bodies.0,
                &colliders.0,
                query_filter,
            );

            query_pipeline
                .cast_shape_nonlinear(motion, &*shape.0, start_time, maxToi, stop_at_penetration)
                .map(|(handle, mut hit)| {
                    if stop_at_penetration && hit.status != ShapeCastStatus::Converged {
                        if let Some(co) = colliders.0.get(handle) {
                            let pos1 = co.position();
                            let pos2 = motion.position_at_time(hit.time_of_impact);
                            crate::geometry::shape::populate_local_nonlinear_hit_contact(
                                narrow_phase.0.query_dispatcher(),
                                pos1,
                                co.shape(),
                                &pos2,
                                &*shape.0,
                                &mut hit,
                            );
                            hit.witness1 = *pos1 * hit.witness1;
                            hit.normal1 = pos1.rotation * hit.normal1;
                        }
                    }
                    RawColliderShapeCastHit { handle, hit }
                })
        })
    }
}
