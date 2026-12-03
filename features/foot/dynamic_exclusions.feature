@routing @foot @dynamic_exclusions
Feature: Foot - Dynamic class exclusions

    Background:
        Given the profile "foot"

    Scenario: A request excludes steps without changing the next request
        Given the node map
            """
            a b c
            d e f
            """
        And the ways
            | nodes | highway | name |
            | ab    | steps   | ab   |
            | bc    | footway | bc   |
            | ad    | footway | ad   |
            | def   | footway | def  |
            | fc    | footway | fc   |
        When I route I should get
            | from | to | route    |
            | a    | c  | ab,bc,bc |
        Given the query options
            | exclude | steps |
        When I route I should get
            | from | to | route        |
            | a    | c  | ad,def,fc,fc |
        Given the query options
            | exclude | none |
        When I route I should get
            | from | to | route    |
            | a    | c  | ab,bc,bc |
