# All modules in one image. Merges every module's source stage, which
# docker-bake.hcl passes in as named contexts (<module>-source).
# Dependencies aren't merged here: a dependencies stage can install packages,
# which COPY can't merge. docker-bake.hcl stacks them instead (all-deps).

########################## source ##########################
FROM base AS source
COPY --from=perception-source ${AP1_WS}/src ${AP1_WS}/src
COPY --from=control-source ${AP1_WS}/src ${AP1_WS}/src
COPY --from=planning-source ${AP1_WS}/src ${AP1_WS}/src
COPY --from=localization-source ${AP1_WS}/src ${AP1_WS}/src

######################## dev-source ########################
# all-dev only: every module above plus mapping. Mapping runs offline, never on
# the car, so all-deploy doesn't carry it (or LIO-SAM, see all-dev-deps).
FROM source AS dev-source
COPY --from=mapping-source ${AP1_WS}/src ${AP1_WS}/src
